/*
 * ============================================================================
 *  task_inclinacao.c  -  Implementação da Task Inclinação
 * ============================================================================
 *  POR QUE POLLING (e não interrupção, como no freio)?
 *   - A chave de esfera quica por centenas de ms: uma interrupção por borda
 *     geraria rajadas inúteis, e a ISR teria de filtrar tudo.
 *   - Nada aqui é crítico em tempo: 600 ms de atraso é aceitável.
 *   - Lendo a 200 ms e confirmando por contagem, a lógica toda roda na task,
 *     sem as restrições de ISR.
 *  Regra prática: interrupção para o que é RÁPIDO e CRÍTICO (freio, Hall);
 *  polling para o que é LENTO e tolerante (inclinação, temperatura).
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bike_state.h"
#include "sensors.h"
#include "task_inclinacao.h"
#include "tasks_config.h"
#include "tasks_eventos.h"

/* Níveis de log: LOGI = mudança de estado confirmada (raro); LOGW = evento
 * descartado; LOGE = falha de leitura, UMA VEZ por sequência de falhas (a
 * 5 Hz, logar a cada ciclo inundaria o terminal). */
static const char *TAG = "task_inclinacao";

_Static_assert((INCLINACAO_PERIODO_MS % portTICK_PERIOD_MS) == 0U,
               "INCLINACAO_PERIODO_MS deve ser multiplo do periodo do tick");

/* Alocação ESTÁTICA (mesma explicação da Task Freio). */
static StaticTask_t s_tcb;
static StackType_t  s_stack[STACK_INCLINACAO_BYTES] __attribute__((aligned(portBYTE_ALIGNMENT)));
static StaticSemaphore_t s_sem_buf;
static SemaphoreHandle_t s_sem_fim = NULL;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool                    s_rodando = false;
static bool                    s_parar   = false;
static TaskHandle_t            s_handle  = NULL;
static task_inclinacao_stats_t s_stats;
static task_inclinacao_cfg_t   s_cfg;
static uint32_t                s_periodo_ms = INCLINACAO_PERIODO_MS;

/* ============================================================================
 *  Lógica PURA
 * ========================================================================== */

bool task_inclinacao_transicao(bool anterior, bool atual, evento_tipo_t *evento)
{
    if (anterior == atual || evento == NULL) {
        return false;
    }
    *evento = atual ? EVT_INCLINACAO_PERIGOSA : EVT_INCLINACAO_NORMAL;
    return true;
}

/* ============================================================================
 *  Auxiliares
 * ========================================================================== */

static void stat_inc(uint32_t *campo)
{
    portENTER_CRITICAL(&s_mux);
    (*campo)++;
    portEXIT_CRITICAL(&s_mux);
}

static bool parar_solicitado(void)
{
    portENTER_CRITICAL(&s_mux);
    const bool p = s_parar;
    portEXIT_CRITICAL(&s_mux);
    return p;
}

/* Sem bloquear (timeout 0): a mesma razão da Task Freio e da Roda. */
static void enviar_evento(evento_tipo_t tipo)
{
    const evento_t e = { .tipo = tipo, .t_us = esp_timer_get_time() };
    if (xQueueSend(s_cfg.fila_eventos, &e, 0) != pdTRUE) {
        stat_inc(&s_stats.eventos_descartados);
        ESP_LOGW(TAG, "fila de eventos cheia: evento %d descartado", (int)tipo);
    }
}

/* ============================================================================
 *  A TASK
 * ========================================================================== */

static void task_inclinacao(void *arg)
{
    (void)arg;
    const TickType_t periodo_ticks = pdMS_TO_TICKS(s_periodo_ms);

    /* O estado do filtro é LOCAL a esta task (sem globais): ninguém mais o lê. */
    sensors_debounce_t filtro;
    sensors_debounce_init(&filtro, false);    /* nasce "normal" */
    bool estavel_anterior = false;
    bool em_falha = false;
    TickType_t acordar = xTaskGetTickCount();

    for (;;) {
        /* Período fixo, sem drift (ver a explicação na Task Roda). */
        const BaseType_t esperou = xTaskDelayUntil(&acordar, periodo_ticks);
        if (parar_solicitado()) {
            break;
        }
        portENTER_CRITICAL(&s_mux);
        s_stats.ciclos++;
        if (esperou != pdTRUE) { s_stats.ciclos_atrasados++; }
        portEXIT_CRITICAL(&s_mux);

        bool bruto = false;
        if (sensors_inclinacao_ler_bruto(&bruto) != ESP_OK) {
            /* Sem leitura confiável: mantém o último estado e conta. */
            stat_inc(&s_stats.falhas);
            if (!em_falha) {
                ESP_LOGE(TAG, "falha ao ler o sensor de inclinacao (estado mantido)");
                em_falha = true;
            }
            continue;
        }
        em_falha = false;

        const bool estavel = sensors_debounce_passo(&filtro, bruto,
                                                    (uint8_t)CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO);

        evento_tipo_t ev;
        if (task_inclinacao_transicao(estavel_anterior, estavel, &ev)) {
            estavel_anterior = estavel;
            stat_inc(&s_stats.transicoes);

            /* Estado ANTES do evento: quem receber o evento já encontra o
             * bike_state atualizado. */
            if (bike_state_set_inclinada(estavel) != ESP_OK) {
                stat_inc(&s_stats.falhas);
                ESP_LOGE(TAG, "falha ao atualizar o bike_state");
            }
            ESP_LOGI(TAG, "inclinacao %s", estavel ? "PERIGOSA" : "normal");
            enviar_evento(ev);
        }
    }

    xSemaphoreGive(s_sem_fim);
    vTaskDelete(NULL);
}

/* ============================================================================
 *  API
 * ========================================================================== */

esp_err_t task_inclinacao_start(const task_inclinacao_cfg_t *cfg)
{
    if (cfg == NULL || cfg->fila_eventos == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint32_t periodo = (cfg->periodo_ms == 0U) ? INCLINACAO_PERIODO_MS : cfg->periodo_ms;
    if (periodo < INCLINACAO_PERIODO_MIN_MS || (periodo % portTICK_PERIOD_MS) != 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_mux);
    if (s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "start chamado com a task ja rodando");
        return ESP_ERR_INVALID_STATE;
    }
    s_rodando = true;
    s_parar   = false;
    s_stats   = (task_inclinacao_stats_t){0};
    portEXIT_CRITICAL(&s_mux);

    s_cfg        = *cfg;
    s_periodo_ms = periodo;
    if (s_sem_fim == NULL) {
        s_sem_fim = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    }
    (void)xSemaphoreTake(s_sem_fim, 0);

    const TaskHandle_t h = xTaskCreateStatic(task_inclinacao, "task_inclinacao",
                                             sizeof(s_stack) / sizeof(s_stack[0]),
                                             NULL, PRIO_INCLINACAO, s_stack, &s_tcb);
    portENTER_CRITICAL(&s_mux);
    s_handle = h;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "iniciada (prio %d, periodo %u ms, %d amostras para confirmar)",
             PRIO_INCLINACAO, (unsigned)periodo, CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO);
    return ESP_OK;
}

esp_err_t task_inclinacao_stop(void)
{
    portENTER_CRITICAL(&s_mux);
    if (!s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_STATE;
    }
    s_parar = true;
    portEXIT_CRITICAL(&s_mux);

    const TickType_t prazo = MS_PARA_TICKS_CEIL(3U * s_periodo_ms + 100U);
    if (xSemaphoreTake(s_sem_fim, prazo) != pdTRUE) {
        ESP_LOGE(TAG, "task nao terminou no prazo");
        return ESP_ERR_TIMEOUT;
    }
    vTaskDelay(MS_PARA_TICKS_CEIL(30U));   /* a IDLE limpa o TCB antes de reusarmos */

    portENTER_CRITICAL(&s_mux);
    s_rodando = false;
    s_handle  = NULL;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

esp_err_t task_inclinacao_stats_obter(task_inclinacao_stats_t *stats)
{
    if (stats == NULL) { return ESP_ERR_INVALID_ARG; }
    portENTER_CRITICAL(&s_mux);
    *stats = s_stats;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

uint32_t task_inclinacao_stack_livre_bytes(void)
{
    portENTER_CRITICAL(&s_mux);
    const TaskHandle_t h = s_handle;
    portEXIT_CRITICAL(&s_mux);
    return (h == NULL) ? 0U : (uint32_t)uxTaskGetStackHighWaterMark(h);
}