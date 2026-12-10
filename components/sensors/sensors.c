/*
 * ============================================================================
 *  sensors.c  -  KY-020 (inclinação) e NTC (temperatura por ADC)
 * ============================================================================
 *
 *  PAPEL: único arquivo que toca nos drivers dos sensores polled.
 *  TASK: nenhuma (biblioteca passiva). COMUNICAÇÃO: nenhuma fila; o estado
 *  interno (flag + handles do ADC) é protegido por portMUX/escrito só no init.
 *
 *  ARQUITETURA INTERNA
 *   1. Lógica PURA (divisor, Beta, debounce, polaridade): sem hardware, testada
 *      sem a placa.
 *   2. Driver fino (GPIO + ADC oneshot + calibração): testado com a placa.
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_check.h"
#include "esp_log.h"

#include "sensors.h"
#include "sensors_private.h"

/* Níveis de log deste módulo:
 *   ESP_LOGI : init/deinit (raros)
 *   ESP_LOGW : uso estranho mas inofensivo (init duplo)
 *   ESP_LOGE : falha real de hardware/driver (ADC em uso, canal inválido)
 *   ESP_LOGD : leitura inválida (sensor desconectado). Em DEBUG de propósito:
 *              a task chama a 1-5 Hz e INFO/WARN encheria o terminal; quem
 *              decide se isso vira alerta é o chamador, pelo código de erro. */
static const char *TAG = "sensors";

_Static_assert(CONFIG_BIKE_GPIO_INCLINACAO != CONFIG_BIKE_GPIO_NTC_ADC,
               "Inclinacao e NTC configurados no mesmo GPIO");

/* Atenuação 12 dB: a mais larga (entrada até ~3,1 V). Com VCC = 3,3 V e NTC
 * perto de 25 °C a saída fica em ~1,65 V, no meio da escala. Com atenuação
 * menor, o ADC saturaria. */
#ifdef CONFIG_BIKE_TEMP_SENSOR_LM35
#define SENS_ADC_ATEN    ADC_ATTEN_DB_2_5   /* saída do LM35 até ~1,25 V, mais exata em baixa tensão */
#else
#define SENS_ADC_ATEN    ADC_ATTEN_DB_12
#endif
#define KELVIN_OFFSET    273.15f

/* ---------------------------------------------------------------------------
 * Estado interno.
 * s_adc, s_cali e s_canal são ESCRITOS só em init/deinit e LIDOS depois que a
 * flag s_inicializado (protegida por portMUX, que age como barreira) vale
 * true. Contrato: init/deinit não podem rodar concorrentes com leituras.
 * O handle de calibração não é thread-safe (doc do IDF): um leitor só.
 * ------------------------------------------------------------------------- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_inicializado = false;
static adc_oneshot_unit_handle_t s_adc  = NULL;
static adc_cali_handle_t         s_cali = NULL;
static adc_channel_t             s_canal;

static bool esta_inicializado(void)
{
    portENTER_CRITICAL(&s_mux);
    bool v = s_inicializado;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

/* ============================================================================
 *  Lógica PURA
 * ========================================================================== */

sensors_ntc_params_t sensors_ntc_params_padrao(void)
{
    const sensors_ntc_params_t p = {
        .vcc_mv           = (float)CONFIG_BIKE_NTC_VCC_MV,
        .r_fixo_ohms      = (float)CONFIG_BIKE_NTC_R_FIXO_OHMS,
        .r0_ohms          = (float)CONFIG_BIKE_NTC_R0_OHMS,
        .t0_c             = (float)CONFIG_BIKE_NTC_T0_C,
        .beta             = (float)CONFIG_BIKE_NTC_BETA,
        .ntc_no_lado_alto = SENSORS_NTC_NO_LADO_ALTO,
        .offset_c         = (float)CONFIG_BIKE_NTC_OFFSET_DECI_C / 10.0f,
    };
    return p;
}

float sensors_lm35_mv_para_celsius(float mv, float offset_c)
{
    /* isfinite pega NaN e infinito; a outra condição, tensão negativa. */
    if (!isfinite(mv) || mv < 0.0f) {
        return NAN;
    }
    return (mv / SENSORS_LM35_MV_POR_GRAU) + offset_c;
}

float sensors_ntc_resistencia_ohms(float mv, const sensors_ntc_params_t *p)
{
    /* "!(x > 0)" em vez de "x <= 0": a forma negada também captura NaN, pois
     * qualquer comparação com NaN é falsa (mesma lição do set_temperatura). */
    if (p == NULL || !(mv > 0.0f) || !(mv < p->vcc_mv)) {
        return NAN;     /* 0 mV = pino em curto; >= VCC = pino aberto/saturado */
    }
    if (p->ntc_no_lado_alto) {
        /* VCC -> NTC -> (saída) -> Rfixo -> GND :  Vout = Vcc * Rf / (Rf + Rntc) */
        return p->r_fixo_ohms * (p->vcc_mv - mv) / mv;
    }
    /* VCC -> Rfixo -> (saída) -> NTC -> GND :  Vout = Vcc * Rntc / (Rf + Rntc) */
    return p->r_fixo_ohms * mv / (p->vcc_mv - mv);
}

float sensors_ntc_resistencia_para_celsius(float r_ntc_ohms, const sensors_ntc_params_t *p)
{
    if (p == NULL || !(r_ntc_ohms > 0.0f) || !(p->r0_ohms > 0.0f) || !(p->beta > 0.0f)) {
        return NAN;
    }
    /* Modelo Beta:  1/T = 1/T0 + (1/B) * ln(R/R0), com T em kelvin.
     * Vale bem numa faixa moderada (aprox. 0-100 °C). Fora dela, a equação
     * completa de Steinhart-Hart com 3 coeficientes é mais precisa. */
    const float t0_k = p->t0_c + KELVIN_OFFSET;
    const float inv_t = (1.0f / t0_k) + (logf(r_ntc_ohms / p->r0_ohms) / p->beta);
    if (!(inv_t > 0.0f)) {
        return NAN;
    }
    return (1.0f / inv_t) - KELVIN_OFFSET;
}

float sensors_ntc_mv_para_celsius(float mv, const sensors_ntc_params_t *p)
{
    const float r = sensors_ntc_resistencia_ohms(mv, p);
    /* NaN se propaga sozinho: NaN + offset continua NaN. */
    return sensors_ntc_resistencia_para_celsius(r, p) + ((p != NULL) ? p->offset_c : 0.0f);
}

bool sensors_nivel_para_ativo(int nivel, bool ativo_alto)
{
    return ((nivel != 0) == ativo_alto);
}

void sensors_debounce_init(sensors_debounce_t *d, bool inicial)
{
    if (d == NULL) { return; }
    d->estavel   = inicial;
    d->candidato = inicial;
    d->contagem  = 0;
}

bool sensors_debounce_passo(sensors_debounce_t *d, bool leitura_bruta, uint8_t necessarias)
{
    if (d == NULL) { return false; }

    if (leitura_bruta == d->estavel) {
        /* Voltou ao valor estável: o "candidato" era ruído, descarta. */
        d->candidato = d->estavel;
        d->contagem  = 0;
        return d->estavel;
    }
    if (leitura_bruta != d->candidato) {
        d->candidato = leitura_bruta;     /* novo candidato: recomeça a contagem */
        d->contagem  = 1;
    } else if (d->contagem < UINT8_MAX) {
        d->contagem++;                    /* satura: evita overflow do uint8 */
    }
    if (d->contagem >= necessarias) {
        d->estavel  = d->candidato;       /* confirmado */
        d->contagem = 0;
    }
    return d->estavel;
}

bool sensors_adc_mv_valido(float mv)
{
    /* Escrita afirmativa: com NaN as duas comparações são falsas, então o
     * resultado é false (inválido), que é o que queremos. */
    return (mv >= SENS_ADC_MV_MIN_VALIDO) && (mv <= SENS_ADC_MV_MAX_VALIDO);
}

/* ============================================================================
 *  Driver fino
 * ========================================================================== */

esp_err_t sensors_init(void)
{
    if (esta_inicializado()) {
        ESP_LOGW(TAG, "init chamado mais de uma vez");
        return ESP_ERR_INVALID_STATE;
    }

    /* Todas as variáveis no topo: o "goto falha" abaixo pula para frente e
     * pular declarações com inicializador é fonte de aviso/bug em C. */
    esp_err_t ret = ESP_OK;
    adc_oneshot_unit_handle_t adc  = NULL;
    adc_cali_handle_t         cali = NULL;
    adc_unit_t    unidade;
    adc_channel_t canal;

    /* 1) KY-020: entrada digital simples. */
    const gpio_config_t gpio_cfg = {
        .pin_bit_mask = 1ULL << SENS_PIN_INCLINACAO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = SENS_INCL_PULLUP ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,   /* é POLLING; a interrupção vem noutro módulo */
    };
    ESP_RETURN_ON_ERROR(gpio_config(&gpio_cfg), TAG, "gpio_config falhou (inclinacao)");

    /* 2) Descobre unidade e canal do ADC a partir do GPIO do menuconfig.
     * Falha com ESP_ERR_NOT_FOUND se o pino não for um pad de ADC. */
    ESP_RETURN_ON_ERROR(adc_oneshot_io_to_channel(SENS_PIN_NTC, &unidade, &canal),
                        TAG, "GPIO %d nao e um pad de ADC", SENS_PIN_NTC);
    /* Exigimos ADC1: o ADC2 é compartilhado com o Wi-Fi (que usaremos na
     * telemetria por MQTT), e a leitura passaria a falhar com ESP_ERR_TIMEOUT. */
    ESP_RETURN_ON_FALSE(unidade == ADC_UNIT_1, ESP_ERR_INVALID_ARG, TAG,
                        "GPIO %d esta no ADC2; use um pino do ADC1 (32-39)", SENS_PIN_NTC);

    /* 3) ADC oneshot: uma conversão sob demanda, cada vez que chamamos read.
     * A alternativa "continuous" (DMA) serve para amostrar rápido e sem parar
     * (áudio, vibração). Para uma temperatura a poucos Hz seria desperdício
     * de DMA e de complexidade.
     * Pode falhar: ESP_ERR_NOT_FOUND se o ADC1 já está reservado,
     * ESP_ERR_NO_MEM. */
    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&unit_cfg, &adc), TAG, "adc_oneshot_new_unit falhou");

    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = SENS_ADC_ATEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_GOTO_ON_ERROR(adc_oneshot_config_channel(adc, canal, &chan_cfg),
                      falha, TAG, "adc_oneshot_config_channel falhou");

    /* 4) Calibração: transforma o código bruto (0..4095) em mV usando os
     * valores de fábrica gravados no eFuse. O Vref real da ESP32 varia
     * entre ~1000 e 1200 mV de chip para chip; sem calibrar, o erro passa
     * de 5 %. Sem eFuse gravado, o driver usa default_vref como estimativa. */
    const adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id     = ADC_UNIT_1,
        .atten       = SENS_ADC_ATEN,
        .bitwidth    = ADC_BITWIDTH_DEFAULT,
        .default_vref = SENS_ADC_VREF_PADRAO_MV,
    };
    ESP_GOTO_ON_ERROR(adc_cali_create_scheme_line_fitting(&cali_cfg, &cali),
                      falha, TAG, "calibracao do ADC falhou");

    s_adc   = adc;
    s_cali  = cali;
    s_canal = canal;
    portENTER_CRITICAL(&s_mux);
    s_inicializado = true;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "inicializado: inclinacao=GPIO%d (ativo %s), NTC=GPIO%d (ADC1 canal %d), %d amostras",
             (int)SENS_PIN_INCLINACAO, SENSORS_INCLINACAO_ATIVO_ALTO ? "alto" : "baixo",
             SENS_PIN_NTC, (int)canal, CONFIG_BIKE_NTC_AMOSTRAS);
    return ESP_OK;

falha:
    /* Desfaz o que foi criado ANTES do erro, para não vazar o ADC1 (um
     * novo init falharia com ESP_ERR_NOT_FOUND). */
    (void)adc_oneshot_del_unit(adc);
    return ret;
}

esp_err_t sensors_deinit(void)
{
    if (!esta_inicializado()) {
        ESP_LOGW(TAG, "deinit chamado sem init");
        return ESP_ERR_INVALID_STATE;
    }
    /* Marca primeiro: leituras que cheguem agora falham limpo com
     * INVALID_STATE em vez de usar um handle sendo destruído. */
    portENTER_CRITICAL(&s_mux);
    s_inicializado = false;
    portEXIT_CRITICAL(&s_mux);

    const esp_err_t r_cali = adc_cali_delete_scheme_line_fitting(s_cali);
    const esp_err_t r_adc  = adc_oneshot_del_unit(s_adc);
    s_cali = NULL;
    s_adc  = NULL;

    /* Aqui gpio_reset_pin é seguro (é ENTRADA; no actuators evitamos porque
     * habilita pull-up e poderia ligar o relé). Libera a reserva do pino. */
    (void)gpio_reset_pin(SENS_PIN_INCLINACAO);

    return (r_cali != ESP_OK) ? r_cali : r_adc;
}

esp_err_t sensors_inclinacao_ler_bruto(bool *inclinado)
{
    ESP_RETURN_ON_FALSE(inclinado != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
                        "sensors_init() nao foi chamado");
    *inclinado = sensors_nivel_para_ativo(gpio_get_level(SENS_PIN_INCLINACAO),
                                          SENSORS_INCLINACAO_ATIVO_ALTO);
    return ESP_OK;
}

esp_err_t sensors_ntc_ler_mv(float *mv)
{
    ESP_RETURN_ON_FALSE(mv != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
                        "sensors_init() nao foi chamado");

    /* Média de várias amostras: o ADC da ESP32 é ruidoso. adc_oneshot_read é
     * thread-safe (usa mutex), mas NÃO pode ser chamado em ISR. Pode falhar
     * com ESP_ERR_TIMEOUT se outro driver estiver usando o ADC (resultado
     * inválido): o erro é propagado.
     * Cada leitura "gira" a CPU por alguns microssegundos esperando a
     * conversão: é um polling curtíssimo do periférico, não uma espera
     * ociosa entre eventos. */
    int soma = 0;
    for (int i = 0; i < CONFIG_BIKE_NTC_AMOSTRAS; i++) {
        int raw = 0;
        ESP_RETURN_ON_ERROR(adc_oneshot_read(s_adc, s_canal, &raw), TAG, "adc_oneshot_read falhou");
        soma += raw;
    }
    const int raw_medio = (soma + CONFIG_BIKE_NTC_AMOSTRAS / 2) / CONFIG_BIKE_NTC_AMOSTRAS; /* arredonda */

    int tensao_mv = 0;
    ESP_RETURN_ON_ERROR(adc_cali_raw_to_voltage(s_cali, raw_medio, &tensao_mv),
                        TAG, "adc_cali_raw_to_voltage falhou");
    *mv = (float)tensao_mv;
    return ESP_OK;
}

esp_err_t sensors_temperatura_ler(float *celsius)
{
    ESP_RETURN_ON_FALSE(celsius != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");

    float mv = 0.0f;
    ESP_RETURN_ON_ERROR(sensors_ntc_ler_mv(&mv), TAG, "leitura do NTC falhou");

    /* Falha de sensor: fora da janela confiável do ADC. Devolver uma
     * temperatura "calculada" a partir de um pino solto seria PIOR que um
     * erro: o sistema acreditaria em um número falso. */
    if (!sensors_adc_mv_valido(mv)) {
        ESP_LOGD(TAG, "NTC fora da faixa valida: %.0f mV (desconectado/curto/saturado?)", (double)mv);
        return ESP_ERR_INVALID_RESPONSE;
    }

    #ifdef CONFIG_BIKE_TEMP_SENSOR_LM35
        const float t = sensors_lm35_mv_para_celsius(mv, (float)CONFIG_BIKE_NTC_OFFSET_DECI_C / 10.0f);
    #else
        const sensors_ntc_params_t p = sensors_ntc_params_padrao();
        const float t = sensors_ntc_mv_para_celsius(mv, &p);
    #endif
    if (isnan(t) || t < SENSORS_TEMP_MIN_C || t > SENSORS_TEMP_MAX_C) {
        ESP_LOGD(TAG, "temperatura implausivel: %.1f C (%.0f mV)", (double)t, (double)mv);
        return ESP_ERR_INVALID_RESPONSE;
    }
    *celsius = t;
    return ESP_OK;
}