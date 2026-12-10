/*
 * test_fixture.c - setUp/tearDown ÚNICOS do app de teste do tasks.
 * O Unity aceita um par setUp/tearDown por app; como Freio e Roda dividem o
 * app, a montagem fica aqui. Os testes pedem a task que querem iniciar.
 * ⚠ Loopback: os pinos do freio e do Hall viram SAÍDA durante os testes.
 *   Desconecte esses módulos (e a carga do relé).
 */
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "unity.h"

#include "actuators.h"
#include "bike_state.h"
#include "sensors_irq.h"
#include "task_freio.h"
#include "task_roda.h"
#include "tasks_amostras.h"
#include "tasks_config.h"
#include "tasks_eventos.h"
#include "test_fixture.h"

#include "sensors.h"
#include "task_inclinacao.h"

#include "task_assistencia.h"
#include "task_telemetria.h"
#define PIN_BOTAO  ((gpio_num_t)CONFIG_BIKE_GPIO_BOTAO_ASSIST)
#ifdef CONFIG_BIKE_BOTAO_ATIVO_ALTO
#define NIVEL_BOTAO_OCIOSO   0
#else
#define NIVEL_BOTAO_OCIOSO   1
#endif

#define PIN_INCL   ((gpio_num_t)CONFIG_BIKE_GPIO_INCLINACAO)
#ifdef CONFIG_BIKE_INCLINACAO_ATIVO_ALTO
#define NIVEL_INCL_OCIOSO   0
#else
#define NIVEL_INCL_OCIOSO   1
#endif

QueueHandle_t g_q_isr_freio  = NULL;
QueueHandle_t g_q_isr_botao  = NULL;
QueueHandle_t g_q_eventos    = NULL;
QueueHandle_t g_q_telemetria = NULL;


#define PIN_FREIO   ((gpio_num_t)CONFIG_BIKE_GPIO_FREIO)
#define PIN_HALL    ((gpio_num_t)CONFIG_BIKE_GPIO_HALL)
#ifdef CONFIG_BIKE_FREIO_ATIVO_ALTO
#define NIVEL_FREIO_OCIOSO   0
#else
#define NIVEL_FREIO_OCIOSO   1
#endif
#ifdef CONFIG_BIKE_HALL_BORDA_DESCIDA
#define NIVEL_HALL_OCIOSO    1
#else
#define NIVEL_HALL_OCIOSO    0
#endif

#define ESPERA_ASSENTAR_MS   100   /* > maior janela de debounce (20 ms) */
#define VELOCIDADE_INICIAL_KMH 20.0f

void fixture_silenciar_modulos(esp_log_level_t nivel)
{
    esp_log_level_set("task_freio",  nivel);
    esp_log_level_set("task_roda",   nivel);
    esp_log_level_set("sensors_irq", nivel);
    esp_log_level_set("actuators",   nivel);
    esp_log_level_set("bike_state",  nivel);
    esp_log_level_set("task_inclinacao", nivel);
    esp_log_level_set("sensors",         nivel);
    esp_log_level_set("task_assistencia", nivel);
    esp_log_level_set("task_telemetria", nivel);
}

static void deletar_fila(QueueHandle_t *q)
{
    if (*q != NULL) { vQueueDelete(*q); *q = NULL; }
}

/* Ordem INVERSA da criação: tasks primeiro (usam o resto), depois ISRs,
 * atuadores e estado, e por fim as filas. */
void fixture_desmontar_tudo(void)
{
    fixture_silenciar_modulos(ESP_LOG_NONE);
    (void)task_freio_stop();
    (void)task_roda_stop();
    (void)sensors_irq_deinit();
    (void)actuators_deinit();
    (void)bike_state_deinit();
    (void)task_telemetria_stop();
    (void)task_assistencia_stop();
    (void)task_freio_stop();
    deletar_fila(&g_q_isr_freio);
    deletar_fila(&g_q_isr_botao);
    deletar_fila(&g_q_eventos);
    deletar_fila(&g_q_telemetria);
    fixture_silenciar_modulos(ESP_LOG_INFO);
    (void)task_freio_stop();
    (void)task_roda_stop();
    (void)task_inclinacao_stop();     /* NOVO */
    (void)sensors_irq_deinit();
    (void)sensors_deinit();           /* NOVO: libera o ADC1 e o pino */
    (void)actuators_deinit();
}

void setUp(void)
{
    fixture_desmontar_tudo();

    /* Ordem de INICIALIZAÇÃO (a mesma do main): filas e estado ANTES das
     * ISRs e das tasks. */
    g_q_isr_freio  = xQueueCreate(FILA_FREIO_ISR_LEN, SENSORS_EVT_ITEM_SIZE);
    g_q_isr_botao  = xQueueCreate(FILA_BOTAO_ISR_LEN, SENSORS_EVT_ITEM_SIZE);
    g_q_eventos    = xQueueCreate(FILA_EVENTOS_LEN, EVENTO_ITEM_SIZE);
    g_q_telemetria = xQueueCreate(FILA_TELEMETRIA_LEN, AMOSTRA_RODA_ITEM_SIZE);
    TEST_ASSERT_NOT_NULL(g_q_isr_freio);
    TEST_ASSERT_NOT_NULL(g_q_isr_botao);
    TEST_ASSERT_NOT_NULL(g_q_eventos);
    TEST_ASSERT_NOT_NULL(g_q_telemetria);

    ESP_ERROR_CHECK(bike_state_init());
    ESP_ERROR_CHECK(actuators_init());
    ESP_ERROR_CHECK(sensors_init()); 
    ESP_ERROR_CHECK(sensors_irq_init(g_q_isr_freio, g_q_isr_botao));

    /* Loopback: freio e Hall como saída, em repouso. Isso pode gerar uma
     * borda espúria: esperamos as janelas passarem e esvaziamos tudo. */
    ESP_ERROR_CHECK(gpio_set_direction(PIN_FREIO, GPIO_MODE_INPUT_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(PIN_FREIO, NIVEL_FREIO_OCIOSO));
    ESP_ERROR_CHECK(gpio_set_direction(PIN_HALL, GPIO_MODE_INPUT_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(PIN_HALL, NIVEL_HALL_OCIOSO));
    ESP_ERROR_CHECK(gpio_set_direction(PIN_INCL, GPIO_MODE_INPUT_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(PIN_INCL, NIVEL_INCL_OCIOSO));
    ESP_ERROR_CHECK(gpio_set_direction(PIN_BOTAO, GPIO_MODE_INPUT_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(PIN_BOTAO, NIVEL_BOTAO_OCIOSO));
    vTaskDelay(pdMS_TO_TICKS(ESPERA_ASSENTAR_MS));
    xQueueReset(g_q_isr_freio);
    xQueueReset(g_q_isr_botao);
    uint32_t lixo = 0;
    ESP_ERROR_CHECK(sensors_hall_pulsos_coletar(&lixo));

    ESP_ERROR_CHECK(bike_state_set_velocidade(VELOCIDADE_INICIAL_KMH, 0));
}

void tearDown(void)
{
    fixture_desmontar_tudo();
}