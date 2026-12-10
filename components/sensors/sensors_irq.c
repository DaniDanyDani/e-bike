/*
 * ============================================================================
 *  sensors_irq.c  -  ISRs de freio, botão e Hall
 * ============================================================================
 *  PAPEL: implementa as ISRs curtas e a API que as tasks usam.
 *  COMUNICAÇÃO: xQueueSendFromISR (freio/botão) e contador com portMUX (Hall).
 *  Veja no sensors_irq.h o raciocínio de por que a ISR só sinaliza.
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "sensors.h"
#include "sensors_irq.h"
#include "sensors_private.h"

/* Níveis de log:
 *   LOGI: init/deinit.  LOGW: init duplo / deinit sem init.
 *   LOGE: falha do driver de GPIO.
 *   NUNCA LOGx dentro das ISRs. */
static const char *TAG = "sensors_irq";

/* Falha de compilação se dois sensores usarem o MESMO pino. */
#define PINOS_DIFERENTES(a, b) \
    _Static_assert((a) != (b), "GPIOs repetidos: " #a " e " #b)
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_FREIO,       CONFIG_BIKE_GPIO_BOTAO_ASSIST);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_FREIO,       CONFIG_BIKE_GPIO_HALL);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_BOTAO_ASSIST, CONFIG_BIKE_GPIO_HALL);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_FREIO,       CONFIG_BIKE_GPIO_INCLINACAO);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_BOTAO_ASSIST, CONFIG_BIKE_GPIO_INCLINACAO);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_HALL,        CONFIG_BIKE_GPIO_INCLINACAO);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_FREIO,       CONFIG_BIKE_GPIO_NTC_ADC);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_BOTAO_ASSIST, CONFIG_BIKE_GPIO_NTC_ADC);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_HALL,        CONFIG_BIKE_GPIO_NTC_ADC);

/* ---------------------------------------------------------------------------
 * Estado de UMA entrada digital (freio ou botão).
 * ultimo_us é escrito SÓ pela ISR (e pelo init, com a interrupção ainda
 * desarmada). Como só um contexto escreve, não precisa de lock. Um uint64
 * em CPU de 32 bits não é atômico, mas ninguém mais o lê durante a operação.
 * ------------------------------------------------------------------------- */
typedef struct {
    gpio_num_t         pino;
    bool               ativo_alto;
    int64_t            janela_us;
    int64_t            ultimo_us;
    sensors_evt_tipo_t tipo;
    QueueHandle_t fila;
} entrada_t;

static entrada_t s_freio = { .pino = SENS_PIN_FREIO, .ativo_alto = SENS_FREIO_ATIVO_ALTO,
                             .janela_us = SENS_FREIO_JANELA_US, .ultimo_us = -1,
                             .tipo = SENSORS_EVT_FREIO, .fila = NULL };
static entrada_t s_botao = { .pino = SENS_PIN_BOTAO, .ativo_alto = SENS_BOTAO_ATIVO_ALTO,
                             .janela_us = SENS_BOTAO_JANELA_US, .ultimo_us = -1,
                             .tipo = SENSORS_EVT_BOTAO, .fila = NULL };

/* Hall: só a janela de debounce. */
static int64_t s_hall_ultimo_us = -1;

/* ---------------------------------------------------------------------------
 * portMUX: dados compartilhados entre ISR e TASKS.
 *
 * Mutex NÃO serve aqui (a ISR não pode bloqueá-lo). portMUX é um spinlock:
 *   - na TASK:  portENTER_CRITICAL(&mux) / portEXIT_CRITICAL(&mux)
 *   - na ISR:   portENTER_CRITICAL_ISR(&mux) / portEXIT_CRITICAL_ISR(&mux)
 * Protege: contador do Hall, contador de eventos perdidos e a flag de init.
 * Seção crítica CURTÍSSIMA: sem log, sem chamar função que bloqueie.
 * Sem lock, "contador++" na ISR e "ler e zerar" na task perderiam contagens
 * (ler->somar->gravar não é atômico).
 * ------------------------------------------------------------------------- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_hall_pulsos = 0;
static uint32_t s_perdidos    = 0;
static bool     s_inicializado = false;
static bool s_isr_service_pronto = false;

static bool irq_inicializado(void)
{
    portENTER_CRITICAL(&s_mux);
    const bool v = s_inicializado;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

/* ============================================================================
 *  Lógica PURA
 * ========================================================================== */

bool sensors_janela_aceita(int64_t ultimo_us, int64_t agora_us, int64_t janela_us)
{
    if (ultimo_us < 0) {
        return true;    /* nunca houve borda aceita */
    }
    return (agora_us - ultimo_us) >= janela_us;
}

/* ============================================================================
 *  ISRs  (rodam em contexto de interrupção: CURTAS, sem bloquear, sem log)
 *  Observação do IDF: como instalamos o serviço com flag 0, estas funções
 *  não precisam de IRAM_ATTR; com ESP_INTR_FLAG_IRAM precisariam (e tudo o
 *  que elas chamam também).
 * ========================================================================== */

static void isr_entrada_digital(void *arg)
{
    entrada_t *e = (entrada_t *)arg;
    const int64_t agora = esp_timer_get_time();   /* ISR-safe */

    if (!sensors_janela_aceita(e->ultimo_us, agora, e->janela_us)) {
        return;                                    /* ruído de contato: ignora */
    }
    e->ultimo_us = agora;

    const sensors_evt_t evt = {
        .tipo         = e->tipo,
        .t_us         = agora,
        .ativo_na_isr = sensors_nivel_para_ativo(gpio_get_level(e->pino), e->ativo_alto),
    };

    /* xQueueSendFromISR: copia o evento para a fila SEM bloquear.
     * 'acordou' vira pdTRUE se isso despertou uma task de prioridade MAIOR
     * que a interrompida; então pedimos a troca de contexto ao sair da ISR
     * (portYIELD_FROM_ISR), para a Task Freio (prio 4) rodar na hora em vez
     * de esperar o próximo tick. Se a fila estiver cheia, a função devolve
     * erro IMEDIATAMENTE (a versão normal xQueueSend esperaria: proibido). */
    BaseType_t acordou = pdFALSE;
    if (xQueueSendFromISR(e->fila, &evt, &acordou) != pdTRUE) {
        portENTER_CRITICAL_ISR(&s_mux);
        s_perdidos++;                              /* conta e segue: sem log */
        portEXIT_CRITICAL_ISR(&s_mux);
    }
    portYIELD_FROM_ISR(acordou);
}

static void isr_hall(void *arg)
{
    (void)arg;
    const int64_t agora = esp_timer_get_time();
    if (!sensors_janela_aceita(s_hall_ultimo_us, agora, SENS_HALL_JANELA_US)) {
        return;
    }
    s_hall_ultimo_us = agora;

    portENTER_CRITICAL_ISR(&s_mux);
    s_hall_pulsos++;
    portEXIT_CRITICAL_ISR(&s_mux);
}

/* ============================================================================
 *  Driver
 * ========================================================================== */

static esp_err_t configurar_entrada(gpio_num_t pino, bool pullup)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pino,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = pullup ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,   /* ainda DESARMADA: ver ordem no init */
    };
    return gpio_config(&cfg);
}

static void desarmar_tudo(void)
{
    const gpio_num_t pinos[] = { SENS_PIN_FREIO, SENS_PIN_BOTAO, SENS_PIN_HALL };
    for (unsigned i = 0; i < sizeof(pinos) / sizeof(pinos[0]); i++) {
        (void)gpio_set_intr_type(pinos[i], GPIO_INTR_DISABLE);
        (void)gpio_isr_handler_remove(pinos[i]);   /* erro ignorado: pode não existir */
    }
}

esp_err_t sensors_irq_init(QueueHandle_t fila_freio, QueueHandle_t fila_botao)
{
    ESP_RETURN_ON_FALSE(fila_freio != NULL && fila_botao != NULL, ESP_ERR_INVALID_ARG, TAG, "fila nula");
    if (irq_inicializado()) {
        ESP_LOGW(TAG, "init chamado mais de uma vez");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t ret = ESP_OK;

    /* Estado limpo ANTES de qualquer ISR poder disparar. */
    s_freio.fila = fila_freio;
    s_botao.fila = fila_botao;
    s_freio.ultimo_us = -1;
    s_botao.ultimo_us = -1;
    s_hall_ultimo_us  = -1;
    portENTER_CRITICAL(&s_mux);
    s_hall_pulsos = 0;
    s_perdidos    = 0;
    portEXIT_CRITICAL(&s_mux);

    /* 1) Pinos como entrada, interrupção ainda desarmada. */
    ESP_GOTO_ON_ERROR(configurar_entrada(SENS_PIN_FREIO, SENS_FREIO_PULLUP), falha, TAG, "gpio_config freio");
    ESP_GOTO_ON_ERROR(configurar_entrada(SENS_PIN_BOTAO, SENS_BOTAO_PULLUP), falha, TAG, "gpio_config botao");
    ESP_GOTO_ON_ERROR(configurar_entrada(SENS_PIN_HALL,  SENS_HALL_PULLUP),  falha, TAG, "gpio_config hall");

    /* 2) Serviço de ISR por pino. É COMPARTILHADO: se outro módulo já o
     * instalou, o IDF devolve ESP_ERR_INVALID_STATE, o que para nós é
     * sucesso. Pode falhar com ESP_ERR_NO_MEM ou ESP_ERR_NOT_FOUND (sem
     * interrupção livre). Flag 0: ver nota de IRAM acima. */
    if (!s_isr_service_pronto) {
        const esp_err_t srv = gpio_install_isr_service(0);
        if (srv != ESP_OK && srv != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "gpio_install_isr_service falhou: %s", esp_err_to_name(srv));
            ret = srv;
            goto falha;
        }
        s_isr_service_pronto = true;
    }

    /* 3) Registra os handlers. Cada pino recebe o seu 'arg' (struct da entrada). */
    ESP_GOTO_ON_ERROR(gpio_isr_handler_add(SENS_PIN_FREIO, isr_entrada_digital, &s_freio), falha, TAG, "handler freio");
    ESP_GOTO_ON_ERROR(gpio_isr_handler_add(SENS_PIN_BOTAO, isr_entrada_digital, &s_botao), falha, TAG, "handler botao");
    ESP_GOTO_ON_ERROR(gpio_isr_handler_add(SENS_PIN_HALL,  isr_hall, NULL),                falha, TAG, "handler hall");

    /* 4) SÓ AGORA arma as interrupções: fila, contadores e handlers já
     * existem. Armar antes deixaria uma borda cair numa ISR sem fila. */
    ESP_GOTO_ON_ERROR(gpio_set_intr_type(SENS_PIN_FREIO, GPIO_INTR_ANYEDGE), falha, TAG, "armar freio");
    ESP_GOTO_ON_ERROR(gpio_set_intr_type(SENS_PIN_BOTAO, GPIO_INTR_ANYEDGE), falha, TAG, "armar botao");
    ESP_GOTO_ON_ERROR(gpio_set_intr_type(SENS_PIN_HALL,  SENS_HALL_INTR),     falha, TAG, "armar hall");

    portENTER_CRITICAL(&s_mux);
    s_inicializado = true;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "inicializado: freio=GPIO%d botao=GPIO%d hall=GPIO%d (janelas %d/%d/%d ms)",
             (int)SENS_PIN_FREIO, (int)SENS_PIN_BOTAO, (int)SENS_PIN_HALL,
             CONFIG_BIKE_FREIO_DEBOUNCE_MS, CONFIG_BIKE_BOTAO_DEBOUNCE_MS, CONFIG_BIKE_HALL_DEBOUNCE_MS);
    return ESP_OK;

falha:
    desarmar_tudo();
    s_freio.fila = NULL;
    s_botao.fila = NULL;
    return ret;
}

esp_err_t sensors_irq_deinit(void)
{
    if (!irq_inicializado()) {
        ESP_LOGW(TAG, "deinit chamado sem init");
        return ESP_ERR_INVALID_STATE;
    }
    portENTER_CRITICAL(&s_mux);
    s_inicializado = false;
    portEXIT_CRITICAL(&s_mux);

    /* Desarma e remove os handlers ANTES de largar a fila: uma ISR que
     * disparasse depois usaria uma fila inexistente. */
    desarmar_tudo();
    s_freio.fila = NULL;
    s_botao.fila = NULL;
    /* gpio_uninstall_isr_service NÃO é chamado: o serviço é compartilhado. */
    return ESP_OK;
}

esp_err_t sensors_freio_acionado(bool *acionado)
{
    ESP_RETURN_ON_FALSE(acionado != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(irq_inicializado(), ESP_ERR_INVALID_STATE, TAG, "sensors_irq_init() nao foi chamado");
    *acionado = sensors_nivel_para_ativo(gpio_get_level(SENS_PIN_FREIO), SENS_FREIO_ATIVO_ALTO);
    return ESP_OK;
}

esp_err_t sensors_botao_pressionado(bool *pressionado)
{
    ESP_RETURN_ON_FALSE(pressionado != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(irq_inicializado(), ESP_ERR_INVALID_STATE, TAG, "sensors_irq_init() nao foi chamado");
    *pressionado = sensors_nivel_para_ativo(gpio_get_level(SENS_PIN_BOTAO), SENS_BOTAO_ATIVO_ALTO);
    return ESP_OK;
}

esp_err_t sensors_hall_pulsos_coletar(uint32_t *pulsos)
{
    ESP_RETURN_ON_FALSE(pulsos != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(irq_inicializado(), ESP_ERR_INVALID_STATE, TAG, "sensors_irq_init() nao foi chamado");
    /* Ler E zerar na MESMA seção crítica: se fossem dois passos, um pulso
     * chegando entre eles seria zerado sem nunca ser contado. */
    portENTER_CRITICAL(&s_mux);
    *pulsos = s_hall_pulsos;
    s_hall_pulsos = 0;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

esp_err_t sensors_eventos_perdidos_obter(uint32_t *perdidos)
{
    ESP_RETURN_ON_FALSE(perdidos != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(irq_inicializado(), ESP_ERR_INVALID_STATE, TAG, "sensors_irq_init() nao foi chamado");
    portENTER_CRITICAL(&s_mux);
    *perdidos = s_perdidos;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}