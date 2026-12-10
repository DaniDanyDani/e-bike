/*
 * ============================================================================
 *  test_sensors.c  -  Testes unitários do componente sensors
 * ============================================================================
 *  TRÊS GRUPOS (rode por tag, não com "*"):
 *    [logica]  funções puras, sem hardware.
 *    [hw]      driver com a placa; NÃO exige sensor ligado.
 *    [lab]     EXIGEM os sensores ligados e interação humana (aquecer, virar).
 *              Servem para calibrar e validar polaridade/fiação no laboratório.
 *  Padrão: ARRANGE -> ACT -> ASSERT.
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "unity.h"

#include "sensors.h"
#include "sensors_private.h"
#include "test_common.h"

#define TAG_LOGICA  "[sensors][logica]"
#define TAG_HW      "[sensors][hw]"
#define TAG_LAB     "[sensors][lab]"

/* Constantes dos testes de bancada */
#define LAB_PERIODO_MS        500
#define LAB_JANELA_MS         8000
#define LAB_DELTA_AQUECER_C   1.0f      /* dedo costuma subir mais de 1 °C em 8 s */
#define LAB_TEMP_AMBIENTE_MIN 5.0f
#define LAB_TEMP_AMBIENTE_MAX 50.0f
#define LAB_PERIODO_TILT_MS   100
#define LAB_AMOSTRAS_PRINT    5

/* Parâmetros FIXOS para os testes puros: independem do menuconfig. Assim o
 * teste não quebra quando você ajusta R_FIXO/BETA no laboratório. */
static sensors_ntc_params_t params_teste(bool no_lado_alto)
{
    const sensors_ntc_params_t p = {
        .vcc_mv = 3300.0f, .r_fixo_ohms = 10000.0f, .r0_ohms = 10000.0f,
        .t0_c = 25.0f, .beta = 3950.0f, .ntc_no_lado_alto = no_lado_alto, .offset_c = 0.0f,
    };
    return p;
}

/* ============================ FIXTURE ===================================== */
void setUp(void)
{
    esp_log_level_set("sensors", ESP_LOG_NONE);   /* deinit "defensivo" avisa no 1º teste */
    (void)sensors_deinit();
    esp_log_level_set("sensors", ESP_LOG_INFO);
    ESP_ERROR_CHECK(sensors_init());
}

void tearDown(void)
{
    irq_teste_encerrar();                          /* ISRs e fila, se algum teste as criou */
    esp_log_level_set("sensors", ESP_LOG_NONE);
    (void)sensors_deinit();
    esp_log_level_set("sensors", ESP_LOG_INFO);
}

static void silenciar_log(void) { esp_log_level_set("sensors", ESP_LOG_NONE); }

/* ============================================================================
 *  [logica] divisor de tensão -> resistência
 * ========================================================================== */

TEST_CASE("resistencia: NTC no lado alto com metade de VCC vale o resistor fixo", TAG_LOGICA)
{
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 10000.0f, sensors_ntc_resistencia_ohms(1650.0f, &p));
}

TEST_CASE("resistencia: NTC no lado baixo com metade de VCC vale o resistor fixo", TAG_LOGICA)
{
    const sensors_ntc_params_t p = params_teste(false);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 10000.0f, sensors_ntc_resistencia_ohms(1650.0f, &p));
}

TEST_CASE("resistencia: NTC no lado alto com 1100 mV vale 20 kohm", TAG_LOGICA)
{
    /* Vout = Vcc/3 => Rf/(Rf+Rntc) = 1/3 => Rntc = 2*Rf. Conta feita à mão. */
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 20000.0f, sensors_ntc_resistencia_ohms(1100.0f, &p));
}

TEST_CASE("resistencia: NTC no lado baixo com 1100 mV vale 5 kohm", TAG_LOGICA)
{
    /* Vout = Vcc/3 => Rntc/(Rf+Rntc) = 1/3 => Rntc = Rf/2. */
    const sensors_ntc_params_t p = params_teste(false);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 5000.0f, sensors_ntc_resistencia_ohms(1100.0f, &p));
}

TEST_CASE("resistencia: as duas topologias sao espelhadas em VCC - mV", TAG_LOGICA)
{
    /* Propriedade: trocar a posição do NTC equivale a refletir a tensão. */
    const sensors_ntc_params_t alto  = params_teste(true);
    const sensors_ntc_params_t baixo = params_teste(false);
    TEST_ASSERT_FLOAT_WITHIN(0.5f,
                             sensors_ntc_resistencia_ohms(800.0f, &alto),
                             sensors_ntc_resistencia_ohms(3300.0f - 800.0f, &baixo));
}

TEST_CASE("resistencia: entradas invalidas devolvem NaN", TAG_LOGICA)
{
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_ohms(0.0f, &p)));      /* curto */
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_ohms(-5.0f, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_ohms(3300.0f, &p)));   /* == VCC: aberto */
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_ohms(NAN, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_ohms(1650.0f, NULL)));
}

/* ============================================================================
 *  [logica] resistência -> °C (modelo Beta)
 * ========================================================================== */

TEST_CASE("celsius: R igual a R0 vale exatamente T0 (25 C)", TAG_LOGICA)
{
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, sensors_ntc_resistencia_para_celsius(10000.0f, &p));
}

TEST_CASE("celsius: valor independente a 50 C (3588 ohm com Beta 3950)", TAG_LOGICA)
{
    /* Valor calculado à parte, por exp(), e que bate com tabelas de NTC 10k B3950.
     * Evita o teste "circular" de conferir a fórmula com ela mesma. */
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 50.0f, sensors_ntc_resistencia_para_celsius(3588.0f, &p));
}

TEST_CASE("celsius: valor independente a 0 C (33620 ohm com Beta 3950)", TAG_LOGICA)
{
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 0.0f, sensors_ntc_resistencia_para_celsius(33620.0f, &p));
}

TEST_CASE("celsius: mais resistencia significa mais frio (monotonia)", TAG_LOGICA)
{
    const sensors_ntc_params_t p = params_teste(true);
    float anterior = sensors_ntc_resistencia_para_celsius(1000.0f, &p);
    for (float r = 1500.0f; r <= 100000.0f; r *= 1.5f) {
        const float t = sensors_ntc_resistencia_para_celsius(r, &p);
        TEST_ASSERT_TRUE_MESSAGE(t < anterior, "temperatura deveria cair quando R sobe");
        anterior = t;
    }
}

TEST_CASE("celsius: ida e volta (T -> R -> T) recupera a temperatura", TAG_LOGICA)
{
    const sensors_ntc_params_t p = params_teste(true);
    const float temps[] = { -10.0f, 0.0f, 25.0f, 50.0f, 80.0f, 100.0f };
    for (unsigned i = 0; i < sizeof(temps) / sizeof(temps[0]); i++) {
        const float tk = temps[i] + 273.15f;
        const float r  = p.r0_ohms * expf(p.beta * (1.0f / tk - 1.0f / (p.t0_c + 273.15f)));
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, temps[i],
                                         sensors_ntc_resistencia_para_celsius(r, &p),
                                         "ida e volta falhou em um dos pontos");
    }
}

TEST_CASE("celsius: entradas invalidas devolvem NaN", TAG_LOGICA)
{
    sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_para_celsius(0.0f, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_para_celsius(-1.0f, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_para_celsius(NAN, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_para_celsius(10000.0f, NULL)));
    p.beta = 0.0f;                                   /* evita divisão por zero */
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_para_celsius(10000.0f, &p)));
}

/* ============================================================================
 *  [logica] mV -> °C completo
 * ========================================================================== */

TEST_CASE("mv_para_celsius: metade de VCC com R fixo = R0 vale 25 C", TAG_LOGICA)
{
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, sensors_ntc_mv_para_celsius(1650.0f, &p));
}

TEST_CASE("mv_para_celsius: offset de calibracao e somado", TAG_LOGICA)
{
    sensors_ntc_params_t p = params_teste(true);
    p.offset_c = 1.5f;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 26.5f, sensors_ntc_mv_para_celsius(1650.0f, &p));
}

TEST_CASE("mv_para_celsius: NTC no lado alto, mais mV significa mais quente", TAG_LOGICA)
{
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_TRUE(sensors_ntc_mv_para_celsius(2000.0f, &p) > sensors_ntc_mv_para_celsius(1650.0f, &p));
    TEST_ASSERT_TRUE(sensors_ntc_mv_para_celsius(1650.0f, &p) > sensors_ntc_mv_para_celsius(1300.0f, &p));
}

TEST_CASE("mv_para_celsius: NTC no lado baixo, mais mV significa mais frio", TAG_LOGICA)
{
    /* É esta inversão que o teste LAB "aquecer o sensor" usa para detectar
     * a topologia errada. */
    const sensors_ntc_params_t p = params_teste(false);
    TEST_ASSERT_TRUE(sensors_ntc_mv_para_celsius(2000.0f, &p) < sensors_ntc_mv_para_celsius(1650.0f, &p));
    TEST_ASSERT_TRUE(sensors_ntc_mv_para_celsius(1650.0f, &p) < sensors_ntc_mv_para_celsius(1300.0f, &p));
}

TEST_CASE("mv_para_celsius: tensao invalida devolve NaN", TAG_LOGICA)
{
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_TRUE(isnan(sensors_ntc_mv_para_celsius(0.0f, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_mv_para_celsius(3300.0f, &p)));
}

TEST_CASE("params_padrao reflete o menuconfig (inclusive a unidade do offset)", TAG_LOGICA)
{
    const sensors_ntc_params_t p = sensors_ntc_params_padrao();
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)CONFIG_BIKE_NTC_VCC_MV, p.vcc_mv);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)CONFIG_BIKE_NTC_R_FIXO_OHMS, p.r_fixo_ohms);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)CONFIG_BIKE_NTC_R0_OHMS, p.r0_ohms);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)CONFIG_BIKE_NTC_BETA, p.beta);
    /* O offset vem em DÉCIMOS de grau: erro clássico de unidade. */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, CONFIG_BIKE_NTC_OFFSET_DECI_C / 10.0f, p.offset_c);
    TEST_ASSERT_EQUAL(SENSORS_NTC_NO_LADO_ALTO, p.ntc_no_lado_alto);
}

/* ============================================================================
 *  [logica] polaridade e debounce
 * ========================================================================== */

TEST_CASE("nivel_para_ativo: ativo-alto", TAG_LOGICA)
{
    TEST_ASSERT_TRUE(sensors_nivel_para_ativo(1, true));
    TEST_ASSERT_FALSE(sensors_nivel_para_ativo(0, true));
}

TEST_CASE("nivel_para_ativo: ativo-baixo", TAG_LOGICA)
{
    TEST_ASSERT_FALSE(sensors_nivel_para_ativo(1, false));
    TEST_ASSERT_TRUE(sensors_nivel_para_ativo(0, false));
}

TEST_CASE("debounce: init define o valor estavel inicial", TAG_LOGICA)
{
    sensors_debounce_t d;
    sensors_debounce_init(&d, true);
    TEST_ASSERT_TRUE(d.estavel);
    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, true, 3));
}

TEST_CASE("debounce: uma leitura divergente isolada nao muda o estado", TAG_LOGICA)
{
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    TEST_ASSERT_FALSE(sensors_debounce_passo(&d, true, 3));
}

TEST_CASE("debounce: N leituras consecutivas confirmam a mudanca", TAG_LOGICA)
{
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    TEST_ASSERT_FALSE(sensors_debounce_passo(&d, true, 3));   /* 1 */
    TEST_ASSERT_FALSE(sensors_debounce_passo(&d, true, 3));   /* 2 */
    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, true, 3));    /* 3: confirmou */
}

TEST_CASE("debounce: ruido alternado nunca muda o estado", TAG_LOGICA)
{
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    for (int i = 0; i < 20; i++) {
        TEST_ASSERT_FALSE(sensors_debounce_passo(&d, (i % 2) == 0, 3));
    }
}

TEST_CASE("debounce: voltar ao valor estavel zera a contagem", TAG_LOGICA)
{
    /* true,true,false,true,true com N=3 nunca confirma: o "false" no meio
     * reinicia a contagem. */
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    const bool seq[] = { true, true, false, true, true };
    bool saida = false;
    for (unsigned i = 0; i < sizeof(seq); i++) {
        saida = sensors_debounce_passo(&d, seq[i], 3);
    }
    TEST_ASSERT_FALSE(saida);
}

TEST_CASE("debounce: voltar tambem exige N leituras (simetria)", TAG_LOGICA)
{
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    for (int i = 0; i < 3; i++) { (void)sensors_debounce_passo(&d, true, 3); }
    TEST_ASSERT_TRUE(d.estavel);

    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, false, 3));   /* 1 */
    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, false, 3));   /* 2 */
    TEST_ASSERT_FALSE(sensors_debounce_passo(&d, false, 3));  /* 3: voltou */
}

TEST_CASE("debounce: necessarias 1 ou 0 equivale a sem filtro", TAG_LOGICA)
{
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, true, 1));
    sensors_debounce_init(&d, false);
    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, true, 0));
}

TEST_CASE("debounce: ponteiro NULL nao quebra", TAG_LOGICA)
{
    sensors_debounce_init(NULL, true);
    TEST_ASSERT_FALSE(sensors_debounce_passo(NULL, true, 3));
}

/* ============================================================================
 *  [hw] driver (não exige sensor ligado)
 * ========================================================================== */

TEST_CASE("init duplo retorna INVALID_STATE", TAG_HW)
{
    silenciar_log();
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_init());
}

TEST_CASE("deinit seguido de init permite reinicializar (libera o ADC1)", TAG_HW)
{
    ASSERT_ESP_OK(sensors_deinit());
    ASSERT_ESP_OK(sensors_init());    /* falharia com ESP_ERR_NOT_FOUND se o ADC1 vazasse */
}

TEST_CASE("deinit sem init retorna INVALID_STATE", TAG_HW)
{
    silenciar_log();
    ASSERT_ESP_OK(sensors_deinit());
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_deinit());
}

TEST_CASE("leituras antes do init retornam INVALID_STATE", TAG_HW)
{
    silenciar_log();
    ASSERT_ESP_OK(sensors_deinit());
    bool b = false;
    float f = 0.0f;
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_inclinacao_ler_bruto(&b));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_ntc_ler_mv(&f));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_temperatura_ler(&f));
}

TEST_CASE("ponteiros NULL retornam INVALID_ARG", TAG_HW)
{
    silenciar_log();
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_inclinacao_ler_bruto(NULL));
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_ntc_ler_mv(NULL));
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_temperatura_ler(NULL));
}

TEST_CASE("inclinacao lida bate com o nivel do pino e a polaridade", TAG_HW)
{
    /* Mantenha o sensor PARADO: se o pino mudar entre as duas leituras, o
     * teste pode falhar por causa do movimento, não do código. */
    bool inclinado = false;
    ASSERT_ESP_OK(sensors_inclinacao_ler_bruto(&inclinado));
    const bool esperado = sensors_nivel_para_ativo(gpio_get_level(SENS_PIN_INCLINACAO),
                                                   SENSORS_INCLINACAO_ATIVO_ALTO);
    TEST_ASSERT_EQUAL(esperado, inclinado);
}

TEST_CASE("ntc_ler_mv devolve tensao dentro da faixa eletrica possivel", TAG_HW)
{
    /* Sem sensor o pino flutua, mas a leitura tem que ser ESP_OK e um valor
     * fisicamente possível (0 até um pouco acima de VCC). */
    float mv = -1.0f;
    ASSERT_ESP_OK(sensors_ntc_ler_mv(&mv));
    TEST_ASSERT_TRUE(mv >= 0.0f);
    TEST_ASSERT_TRUE(mv <= (float)CONFIG_BIKE_NTC_VCC_MV + 300.0f);
}

TEST_CASE("temperatura_ler devolve OK plausivel ou INVALID_RESPONSE, nunca lixo", TAG_HW)
{
    silenciar_log();
    float t = 0.0f;
    const esp_err_t err = sensors_temperatura_ler(&t);
    TEST_ASSERT_TRUE_MESSAGE(err == ESP_OK || err == ESP_ERR_INVALID_RESPONSE,
                             "esperado OK ou INVALID_RESPONSE");
    if (err == ESP_OK) {
        TEST_ASSERT_TRUE(t >= SENSORS_TEMP_MIN_C && t <= SENSORS_TEMP_MAX_C);
    }
}

/* ============================================================================
 *  [lab] exigem sensores ligados e interação humana
 * ========================================================================== */

TEST_CASE("LAB: imprime mV, resistencia e temperatura (anote para calibrar)", TAG_LAB)
{
    const sensors_ntc_params_t p = sensors_ntc_params_padrao();
    for (int i = 0; i < LAB_AMOSTRAS_PRINT; i++) {
        float mv = 0.0f;
        ASSERT_ESP_OK(sensors_ntc_ler_mv(&mv));
        ESP_LOGI("lab", "mV=%.0f  R_ntc=%.0f ohm  T=%.1f C", (double)mv,
                 (double)sensors_ntc_resistencia_ohms(mv, &p),
                 (double)sensors_ntc_mv_para_celsius(mv, &p));
        vTaskDelay(pdMS_TO_TICKS(LAB_PERIODO_MS));
    }
}

TEST_CASE("LAB: temperatura ambiente plausivel com o sensor ligado", TAG_LAB)
{
    float t = 0.0f;
    ASSERT_ESP_OK(sensors_temperatura_ler(&t));
    TEST_ASSERT_TRUE_MESSAGE(t > LAB_TEMP_AMBIENTE_MIN && t < LAB_TEMP_AMBIENTE_MAX,
        "fora de 5..50 C: confira R_FIXO, R0, BETA, VCC e a fiacao (3V3, GND, S)");
}

TEST_CASE("LAB: aquecer o NTC com o dedo faz a temperatura subir", TAG_LAB)
{
    float base = 0.0f;
    ASSERT_ESP_OK(sensors_temperatura_ler(&base));
    ESP_LOGW("lab", ">>> SEGURE o NTC entre os dedos por %d s <<<", LAB_JANELA_MS / 1000);

    float maximo = base;
    for (int ms = 0; ms < LAB_JANELA_MS; ms += LAB_PERIODO_MS) {
        float t = 0.0f;
        vTaskDelay(pdMS_TO_TICKS(LAB_PERIODO_MS));
        if (sensors_temperatura_ler(&t) == ESP_OK && t > maximo) { maximo = t; }
    }
    TEST_ASSERT_TRUE_MESSAGE(maximo > base + LAB_DELTA_AQUECER_C,
        "a temperatura nao subiu: se CAIU, inverta BIKE_NTC_NO_LADO_ALTO");
}

TEST_CASE("LAB: em repouso a inclinacao e estavel e false", TAG_LAB)
{
    /* 10 leituras em 1 s: um pino flutuando tende a oscilar, e o teste exige
     * estabilidade além do valor. */
    for (int i = 0; i < 10; i++) {
        bool inclinado = true;
        ASSERT_ESP_OK(sensors_inclinacao_ler_bruto(&inclinado));
        TEST_ASSERT_FALSE_MESSAGE(inclinado,
            "veio true em repouso: inverta BIKE_INCLINACAO_ATIVO_ALTO ou confira a fiacao");
        vTaskDelay(pdMS_TO_TICKS(LAB_PERIODO_TILT_MS));
    }
}

TEST_CASE("LAB: inclinar o sensor e confirmado pelo debounce", TAG_LAB)
{
    /* Usa o mesmo filtro que a Task Inclinação usará: só passa se o valor
     * ficar true por BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO leituras seguidas. */
    ESP_LOGW("lab", ">>> INCLINE o KY-020 e MANTENHA dentro de %d s <<<", LAB_JANELA_MS / 1000);
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    bool confirmado = false;
    for (int ms = 0; ms < LAB_JANELA_MS && !confirmado; ms += LAB_PERIODO_TILT_MS) {
        bool bruto = false;
        ASSERT_ESP_OK(sensors_inclinacao_ler_bruto(&bruto));
        confirmado = sensors_debounce_passo(&d, bruto, CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO);
        vTaskDelay(pdMS_TO_TICKS(LAB_PERIODO_TILT_MS));
    }
    TEST_ASSERT_TRUE_MESSAGE(confirmado, "inclinacao nao confirmada: confira a fiacao e o GPIO");
}

TEST_CASE("LAB: inclinar o sensor muda a leitura para true", TAG_LAB)
{
    ESP_LOGW("lab", ">>> INCLINE o KY-020 dentro de %d s <<<", LAB_JANELA_MS / 1000);
    bool visto = false;
    for (int ms = 0; ms < LAB_JANELA_MS && !visto; ms += LAB_PERIODO_TILT_MS) {
        bool inclinado = false;
        ASSERT_ESP_OK(sensors_inclinacao_ler_bruto(&inclinado));
        visto = inclinado;
        vTaskDelay(pdMS_TO_TICKS(LAB_PERIODO_TILT_MS));
    }
    TEST_ASSERT_TRUE_MESSAGE(visto, "nao detectou inclinacao: confira a fiacao e o GPIO");
}

TEST_CASE("adc_mv_valido: abaixo do minimo e invalido", TAG_LOGICA)
{
    TEST_ASSERT_FALSE(sensors_adc_mv_valido(SENS_ADC_MV_MIN_VALIDO - 1.0f));
}

TEST_CASE("adc_mv_valido: no minimo exato e valido", TAG_LOGICA)
{
    TEST_ASSERT_TRUE(sensors_adc_mv_valido(SENS_ADC_MV_MIN_VALIDO));
}

TEST_CASE("adc_mv_valido: no maximo exato e valido", TAG_LOGICA)
{
    TEST_ASSERT_TRUE(sensors_adc_mv_valido(SENS_ADC_MV_MAX_VALIDO));
}

TEST_CASE("adc_mv_valido: acima do maximo e invalido", TAG_LOGICA)
{
    TEST_ASSERT_FALSE(sensors_adc_mv_valido(SENS_ADC_MV_MAX_VALIDO + 1.0f));
}

TEST_CASE("adc_mv_valido: NaN e invalido", TAG_LOGICA)
{
    TEST_ASSERT_FALSE(sensors_adc_mv_valido(NAN));
}

TEST_CASE("adc_mv_valido: REGRESSAO 142 mV (pino aberto medido) e invalido", TAG_LOGICA)
{
#ifdef CONFIG_BIKE_TEMP_SENSOR_LM35
    TEST_IGNORE_MESSAGE("regressao especifica do NTC");
#else
    TEST_ASSERT_FALSE(sensors_adc_mv_valido(142.0f));
#endif
}

TEST_CASE("lm35: 250 mV valem 25 C", TAG_LOGICA)
{
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, sensors_lm35_mv_para_celsius(250.0f, 0.0f));
}

TEST_CASE("lm35: 1000 mV valem 100 C", TAG_LOGICA)
{
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, sensors_lm35_mv_para_celsius(1000.0f, 0.0f));
}

TEST_CASE("lm35: o offset de calibracao e somado", TAG_LOGICA)
{
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 23.5f, sensors_lm35_mv_para_celsius(250.0f, -1.5f));
}

TEST_CASE("lm35: tensao negativa, NaN e infinito devolvem NaN", TAG_LOGICA)
{
    TEST_ASSERT_TRUE(isnan(sensors_lm35_mv_para_celsius(-1.0f, 0.0f)));
    TEST_ASSERT_TRUE(isnan(sensors_lm35_mv_para_celsius(NAN, 0.0f)));
    TEST_ASSERT_TRUE(isnan(sensors_lm35_mv_para_celsius(INFINITY, 0.0f)));
}

/*
 * ============================================================================
 *  O QUE OBSERVAR AO RODAR
 * ============================================================================
 *  1. Rode por grupo:  [logica] (sem placa), depois [hw]. Só então [lab] com
 *     os sensores ligados. Não use "*": os [lab] falham sem sensor.
 *  2. Esperado: [logica] 28 testes e [hw] 8 testes sem falhas.
 *  3. No [lab] "imprime", sensor em repouso a ~25 °C com R fixo = R0 = 10k:
 *     mV perto de 1650 e T perto da temperatura da sala. Fora disso, ajuste o
 *     menuconfig (R_FIXO, R0, BETA, VCC) e rode de novo.
 *  4. O [lab] "aquecer" é o detector de topologia: se falhar com a
 *     mensagem "CAIU", inverta BIKE_NTC_NO_LADO_ALTO.
 *  5. Se ESP_ERR_INVALID_RESPONSE aparecer com o sensor ligado, olhe os mV: perto de 0
 *     = fio solto no GND/curto; perto de 3100+ = pino aberto ou saturado.
 *
 * ============================================================================
 *  ARMADILHAS COMUNS
 * ============================================================================
 *  1. Alimentar o módulo com 5 V: o sinal pode passar de 3,3 V e queimar o
 *     pino da ESP32. Use 3V3.
 *  2. Usar pino do ADC2 com Wi-Fi: a leitura falha. O init recusa o pino.
 *  3. Confiar em temperatura calculada de um pino solto: por isso há a
 *     janela de tensão válida e o ESP_ERR_INVALID_RESPONSE.
 *  4. Comparar float com NaN usando <, > ou ==: sempre falso. Use isnan() e
 *     "!(x > 0)".
 *  5. Esquecer que Kconfig não tem float: offset em décimos de grau,
 *     divida por 10.0f (e há um teste cobrindo isso).
 *  6. Debounce com delay bloqueante: o certo é filtrar por contagem de
 *     amostras (sem travar a task).
 *  7. Chamar adc_oneshot_read de uma ISR: não é permitido (usa mutex).
 *  8. Teste [hw] de inclinação com o sensor sendo mexido: leituras
 *     discordantes por causa do movimento, não do código.
 *
 * ============================================================================
 *  EXERCÍCIO SUGERIDO
 * ============================================================================
 *  Implemente sensors_temperatura_ler_filtrada(): média móvel de 8 leituras
 *  de temperatura, descartando as que retornem INVALID_RESPONSE. Escreva
 *  ANTES o teste puro de uma função sensors_media_movel_passo(estado, nova)
 *  (sem hardware): janela vazia, janela cheia, e que uma leitura inválida
 *  não contamina a média. Pergunta: por que o filtro fica na lógica pura e
 *  não dentro do driver?
 * ============================================================================
 */