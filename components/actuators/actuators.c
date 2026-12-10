/*
 * ============================================================================
 *  actuators.c  -  Implementação dos atuadores (relé, PWM do motor, alerta)
 * ============================================================================
 *
 *  PAPEL: único arquivo que toca nos registradores/drivers dos atuadores.
 *  TASK: nenhuma (biblioteca passiva, chamada no contexto de quem usa).
 *  COMUNICAÇÃO: não usa filas nem mutex. O pouco estado interno (flag de
 *  inicialização e último duty) é protegido por portMUX.
 *
 *  Todo atuador nasce DESLIGADO, e qualquer falha deve deixá-lo desligado.
 *  Um motor ligado por engano é um acidente; um motor desligado por engano é
 *  só um incômodo.
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_check.h"
#include "esp_log.h"

#include "actuators.h"
#include "actuators_private.h"

static const char *TAG = "actuators";

/* Falha de compilação se dois atuadores forem configurados no MESMO pino.
 * É a forma mais barata de detectar um erro de menuconfig: antes de gravar
 * na placa. _Static_assert é avaliado em tempo de compilação, sem custo. */
_Static_assert(CONFIG_BIKE_GPIO_RELE_CARREGADOR != CONFIG_BIKE_GPIO_MOTOR_PWM,
               "Rele e motor configurados no mesmo GPIO");
_Static_assert(CONFIG_BIKE_GPIO_RELE_CARREGADOR != CONFIG_BIKE_GPIO_ALERTA,
               "Rele e alerta configurados no mesmo GPIO");
_Static_assert(CONFIG_BIKE_GPIO_MOTOR_PWM != CONFIG_BIKE_GPIO_ALERTA,
               "Motor e alerta configurados no mesmo GPIO");

/* ---------------------------------------------------------------------------
 * Estado interno + portMUX
 *
 * portMUX_TYPE é um SPINLOCK: segura os DOIS núcleos do ESP32 (um mutex só
 * bloqueia a task). portENTER_CRITICAL desabilita interrupções no núcleo
 * atual e gira esperando o outro núcleo soltar o lock.
 * ------------------------------------------------------------------------- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool    s_inicializado = false;
static uint8_t s_motor_pct    = 0;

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

uint32_t actuators_pct_para_duty(uint8_t pct)
{
    if (pct > ACTUATORS_PCT_MAX) {
        pct = (uint8_t)ACTUATORS_PCT_MAX;
    }
    return ((uint32_t)pct * ACTUATORS_MOTOR_DUTY_MAX + 50U) / 100U;
}

uint32_t actuators_nivel_rele(bool ligado, bool ativo_alto)
{
    return (ligado == ativo_alto) ? 1U : 0U;
}

uint8_t actuators_rampa_proximo_passo(uint8_t atual_pct, uint8_t alvo_pct, uint8_t passo_pct)
{
    if (alvo_pct  > ACTUATORS_PCT_MAX) { alvo_pct  = (uint8_t)ACTUATORS_PCT_MAX; }
    if (atual_pct > ACTUATORS_PCT_MAX) { atual_pct = (uint8_t)ACTUATORS_PCT_MAX; }

    if (passo_pct == 0U || atual_pct == alvo_pct) {
        return alvo_pct;
    }
    if (atual_pct < alvo_pct) {
        /* uint16_t evita overflow de uint8_t em 250 + 10 */
        uint16_t proximo = (uint16_t)atual_pct + passo_pct;
        return (proximo >= alvo_pct) ? alvo_pct : (uint8_t)proximo;
    }
    /* descendo: compara a distância primeiro para não "dar a volta" em unsigned */
    return ((atual_pct - alvo_pct) <= passo_pct) ? alvo_pct : (uint8_t)(atual_pct - passo_pct);
}

/* ============================================================================
 *  Driver fino
 * ========================================================================== */

/*
 * GPIO_MODE_INPUT_OUTPUT (e não só OUTPUT): mantém o buffer de entrada
 * ligado, o que permite ler de volta o nível real do pino com gpio_get_level.*/
static esp_err_t configurar_saida(gpio_num_t pino, uint32_t nivel_inicial)
{
    /* Pré-carrega o nível antes de ligar o driver de saída*/
    (void)gpio_set_level(pino, nivel_inicial);

    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pino,
        .mode         = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&cfg), TAG, "gpio_config falhou no GPIO %d", (int)pino);
    return gpio_set_level(pino, nivel_inicial);
}

esp_err_t actuators_init(void)
{
    if (esta_inicializado()) {
        ESP_LOGW(TAG, "init chamado mais de uma vez");
        return ESP_ERR_INVALID_STATE;
    }

    /* 1) Saídas digitais, já no estado seguro. */
    ESP_RETURN_ON_ERROR(
        configurar_saida(ACT_PIN_RELE, actuators_nivel_rele(false, ACTUATORS_RELE_ATIVO_ALTO)),
        TAG, "falha ao configurar rele");
    ESP_RETURN_ON_ERROR(
        configurar_saida(ACT_PIN_ALERTA, ACT_ALERTA_NIVEL_DESLIGADO),
        TAG, "falha ao configurar alerta");

    /* 2) PWM do motor com LEDC.*/
    const ledc_timer_config_t timer = {
        .speed_mode      = ACT_MOTOR_LEDC_MODE,
        .duty_resolution = (ledc_timer_bit_t)ACTUATORS_MOTOR_PWM_BITS,
        .timer_num       = ACT_MOTOR_LEDC_TIMER,
        .freq_hz         = CONFIG_BIKE_MOTOR_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    /* Pode falhar: ESP_ERR_INVALID_ARG se frequência x resolução não couber no
     * divisor do clock (ex.: 40 kHz com 14 bits). */
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), TAG, "ledc_timer_config falhou");

    const ledc_channel_config_t canal = {
        .gpio_num   = ACT_PIN_MOTOR,
        .speed_mode = ACT_MOTOR_LEDC_MODE,
        .channel    = ACT_MOTOR_LEDC_CANAL,
        // .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = ACT_MOTOR_LEDC_TIMER,
        .duty       = 0,     /* nasce com motor parado */
        .flags.output_invert = ACT_MOTOR_INVERTIDO,
        .hpoint     = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&canal), TAG, "ledc_channel_config falhou");
    
    /* OBS: se uma etapa acima falhar, as anteriores ficam configuradas, mas
     * em estado seguro. Aceitável aqui; um driver de produção desfaria tudo. */

    portENTER_CRITICAL(&s_mux);
    s_inicializado = true;
    s_motor_pct    = 0;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "inicializado: rele=GPIO%d (ativo %s), motor=GPIO%d @ %d Hz, alerta=GPIO%d",
             (int)ACT_PIN_RELE, ACTUATORS_RELE_ATIVO_ALTO ? "alto" : "baixo",
             (int)ACT_PIN_MOTOR, CONFIG_BIKE_MOTOR_PWM_FREQ_HZ, (int)ACT_PIN_ALERTA);
    return ESP_OK;
}

esp_err_t actuators_deinit(void)
{
    if (!esta_inicializado()) {
        ESP_LOGW(TAG, "deinit chamado sem init");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = actuators_desligar_tudo();

    (void)ledc_stop(ACT_MOTOR_LEDC_MODE, ACT_MOTOR_LEDC_CANAL, 0);
    
    portENTER_CRITICAL(&s_mux);
    s_inicializado = false;
    s_motor_pct    = 0;
    portEXIT_CRITICAL(&s_mux);
    return err;
}

esp_err_t actuators_carregador_set(bool ligado)
{
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
                        "actuators_init() nao foi chamado");

    ESP_RETURN_ON_ERROR(
        gpio_set_level(ACT_PIN_RELE, actuators_nivel_rele(ligado, ACTUATORS_RELE_ATIVO_ALTO)),
        TAG, "gpio_set_level do rele falhou");

    ESP_LOGI(TAG, "carregador %s", ligado ? "LIGADO" : "desligado");
    return ESP_OK;
}

esp_err_t actuators_carregador_esta_ligado(bool *ligado)
{
    ESP_RETURN_ON_FALSE(ligado != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
                        "actuators_init() nao foi chamado");

    int nivel = gpio_get_level(ACT_PIN_RELE);
    *ligado = ((uint32_t)nivel == actuators_nivel_rele(true, ACTUATORS_RELE_ATIVO_ALTO));
    return ESP_OK;
}

esp_err_t actuators_motor_set_duty_pct(uint8_t pct)
{
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
                        "actuators_init() nao foi chamado");
    ESP_RETURN_ON_FALSE(pct <= ACTUATORS_PCT_MAX, ESP_ERR_INVALID_ARG, TAG,
                        "duty %u%% invalido (max %u%%)", (unsigned)pct, (unsigned)ACTUATORS_PCT_MAX);
    ESP_RETURN_ON_ERROR(
        ledc_set_duty(ACT_MOTOR_LEDC_MODE, ACT_MOTOR_LEDC_CANAL, actuators_pct_para_duty(pct)),
        TAG, "ledc_set_duty falhou");
    ESP_RETURN_ON_ERROR(
        ledc_update_duty(ACT_MOTOR_LEDC_MODE, ACT_MOTOR_LEDC_CANAL),
        TAG, "ledc_update_duty falhou");

    portENTER_CRITICAL(&s_mux);
    s_motor_pct = pct;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGD(TAG, "motor duty = %u%%", (unsigned)pct);
    return ESP_OK;
}

esp_err_t actuators_motor_get_duty_pct(uint8_t *pct)
{
    ESP_RETURN_ON_FALSE(pct != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
                        "actuators_init() nao foi chamado");
    portENTER_CRITICAL(&s_mux);
    *pct = s_motor_pct;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

esp_err_t actuators_alerta_set(bool ligado)
{
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
                        "actuators_init() nao foi chamado");
    ESP_RETURN_ON_ERROR(
        gpio_set_level(ACT_PIN_ALERTA, ligado ? ACT_ALERTA_NIVEL_LIGADO : ACT_ALERTA_NIVEL_DESLIGADO),
        TAG, "gpio_set_level do alerta falhou");
    ESP_LOGD(TAG, "alerta %s", ligado ? "ligado" : "desligado");
    return ESP_OK;
}

esp_err_t actuators_desligar_tudo(void)
{
    /* Ordem de segurança: primeiro a fonte de movimento (motor), depois a
     * carga elétrica (carregador), por último o aviso. Todos são tentados
     * mesmo que um falhe: "não consegui parar o motor" não pode impedir
     * que o relé seja desligado. Retorna o PRIMEIRO erro encontrado. */
    esp_err_t r_motor = actuators_motor_set_duty_pct(0);
    esp_err_t r_carr  = actuators_carregador_set(false);
    esp_err_t r_alert = actuators_alerta_set(false);

    if (r_motor != ESP_OK) { return r_motor; }
    if (r_carr  != ESP_OK) { return r_carr;  }
    return r_alert;
}