/*
 * ============================================================================
 *  task_roda.c  -  Implementação da Task Roda
 * ============================================================================
 *  FLUXO DE CADA CICLO
 *   1. xTaskDelayUntil: dorme até o próximo múltiplo do período.
 *   2. Mede o intervalo REAL desde a última coleta (esp_timer).
 *   3. Coleta os pulsos do Hall (atômico), calcula a velocidade da amostra,
 *      descarta se implausível, alimenta a janela móvel.
 *   4. Grava no bike_state e envia a amostra à telemetria (sem bloquear).
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bike_state.h"
#include "sensors_irq.h"
#include "task_roda.h"
#include "tasks_amostras.h"
#include "tasks_config.h"

/* Níveis de log: LOGI = start; LOGW = amostra descartada por implausível
 * (indica ruído real: o aluno quer ver); LOGE = falha de sensor/estado.
 * Amostra de telemetria descartada NÃO loga (pode ocorrer a cada ciclo se a
 * telemetria estiver lenta): só o contador. Nada loga a cada ciclo normal. */
static const char *TAG = "task_roda";

/* xTaskDelayUntil exige período múltiplo do tick, senão o arredondamento
 * acumula erro. Falha na compilação se alguém mudar RODA_PERIODO_MS para
 * um valor incompatível com o tick configurado. */
_Static_assert((RODA_PERIODO_MS % portTICK_PERIOD_MS) == 0U,
               "RODA_PERIODO_MS deve ser multiplo do periodo do tick");
_Static_assert(CONFIG_BIKE_RODA_JANELA_AMOSTRAS <= RODA_JANELA_MAX,
               "janela configurada maior que RODA_JANELA_MAX");

/* Alocação ESTÁTICA (mesma explicação da Task Freio). */
static StaticTask_t s_tcb;
static StackType_t  s_stack[STACK_RODA_BYTES] __attribute__((aligned(portBYTE_ALIGNMENT)));
static StaticSemaphore_t s_sem_buf;
static SemaphoreHandle_t s_sem_fim = NULL;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool              s_rodando = false;
static bool              s_parar   = false;
static TaskHandle_t      s_handle  = NULL;
static task_roda_stats_t s_stats;
static task_roda_cfg_t   s_cfg;
static uint32_t          s_periodo_ms = RODA_PERIODO_MS;

/* ============================================================================
 *  Lógica PURA
 * ========================================================================== */

float roda_velocidade_kmh(uint32_t pulsos, uint32_t intervalo_ms, float circ_mm, float pulsos_por_volta)
{
    if (intervalo_ms == 0U || !(circ_mm > 0.0f) || !(pulsos_por_volta > 0.0f)) {
        return NAN;
    }
    const float voltas = (float)pulsos / pulsos_por_volta;
    return voltas * circ_mm / (float)intervalo_ms * 3.6f;
}

void roda_janela_init(roda_janela_t *j, uint8_t tamanho)
{
    if (j == NULL) { return; }
    memset(j, 0, sizeof(*j));
    if (tamanho < 1U) { tamanho = 1U; }
    if (tamanho > RODA_JANELA_MAX) { tamanho = (uint8_t)RODA_JANELA_MAX; }
    j->tamanho = tamanho;
}

void roda_janela_adicionar(roda_janela_t *j, uint32_t pulsos, uint32_t intervalo_ms)
{
    /* Intervalo 0 não tem significado físico (e quebraria a divisão). */
    if (j == NULL || j->tamanho == 0U || intervalo_ms == 0U) { return; }
    j->pulsos[j->proximo]       = pulsos;
    j->intervalo_ms[j->proximo] = intervalo_ms;
    j->proximo = (uint8_t)((j->proximo + 1U) % j->tamanho);   /* buffer circular */
    if (j->preenchidas < j->tamanho) { j->preenchidas++; }
}

float roda_janela_velocidade_kmh(const roda_janela_t *j, float circ_mm, float pulsos_por_volta)
{
    if (j == NULL) { return NAN; }
    /* Posições 0..preenchidas-1 têm dado, tanto com o buffer parcial quanto
     * cheio (cheio: preenchidas == tamanho). */
    uint32_t soma_pulsos = 0;
    uint32_t soma_ms     = 0;
    for (uint8_t i = 0; i < j->preenchidas; i++) {
        soma_pulsos += j->pulsos[i];
        soma_ms     += j->intervalo_ms[i];
    }
    if (soma_ms == 0U) {
        return 0.0f;     /* sem dados = parado */
    }
    return roda_velocidade_kmh(soma_pulsos, soma_ms, circ_mm, pulsos_por_volta);
}

bool roda_velocidade_plausivel(float kmh)
{
    /* Escrita afirmativa: com NaN as duas comparações são falsas => false. */
    return (kmh >= 0.0f) && (kmh <= VELOCIDADE_MAX_PLAUSIVEL_KMH);
}

bool roda_intervalo_valido(int64_t intervalo_us, uint32_t periodo_ms)
{
    const int64_t minimo_us = ((int64_t)periodo_ms * 1000 * RODA_INTERVALO_MIN_PCT) / 100;
    return intervalo_us >= minimo_us;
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

static void registrar_ciclo(int64_t t_us, int64_t anterior_us, int64_t periodo_us, bool atrasado)
{
    portENTER_CRITICAL(&s_mux);
    s_stats.ciclos++;
    if (s_stats.ciclos == 1U) { s_stats.t_primeiro_us = t_us; }
    s_stats.t_ultimo_us = t_us;
    if (atrasado) { s_stats.ciclos_atrasados++; }
    if (anterior_us >= 0) {
        int64_t d = (t_us - anterior_us) - periodo_us;
        if (d < 0) { d = -d; }
        if ((uint32_t)d > s_stats.desvio_max_us) { s_stats.desvio_max_us = (uint32_t)d; }
    }
    portEXIT_CRITICAL(&s_mux);
}

/* ============================================================================
 *  A TASK
 * ========================================================================== */

static void task_roda(void *arg)
{
    (void)arg;
    const uint32_t periodo_ms    = s_periodo_ms;
    const TickType_t periodo_ticks = pdMS_TO_TICKS(periodo_ms);
    const int64_t  periodo_us    = (int64_t)periodo_ms * 1000;
    const float    circ          = (float)CONFIG_BIKE_RODA_CIRCUNFERENCIA_MM;
    const float    ppv           = (float)CONFIG_BIKE_RODA_PULSOS_POR_VOLTA;

    roda_janela_t janela;
    roda_janela_init(&janela, CONFIG_BIKE_RODA_JANELA_AMOSTRAS);
    uint32_t pulsos_total   = 0;
    float    v_valida       = 0.0f;
    int64_t  t_coleta_us    = esp_timer_get_time();
    int64_t  t_ciclo_ant_us = -1;

    /* xLastWakeTime: referência do PRÓXIMO despertar. Inicializada UMA vez
     * com o tick atual; daí em diante só o xTaskDelayUntil a modifica. */
    TickType_t acordar = xTaskGetTickCount();

    for (;;) {
        /* xTaskDelayUntil x vTaskDelay (o ponto central deste módulo):
         *   vTaskDelay(P)      espera P ticks A PARTIR DE AGORA. Se o trabalho
         *                      do ciclo leva T, o período real é P + T, e o erro
         *                      se ACUMULA: depois de 100 ciclos são 100*T de
         *                      atraso. A "velocidade a cada 500 ms" viraria a
         *                      cada 530 ms, e o odômetro andaria torto.
         *   xTaskDelayUntil    espera até um INSTANTE ABSOLUTO (anterior + P).
         *                      O trabalho do ciclo é "descontado" da espera;
         *                      o período fica fixo e não acumula erro.
         * Retorno: pdTRUE = esperou; pdFALSE = o instante já tinha passado
         * (ciclo atrasado), e a task segue SEM dormir para se recuperar. */
        const BaseType_t esperou = xTaskDelayUntil(&acordar, periodo_ticks);
        const int64_t t_ciclo_us = esp_timer_get_time();

        if (parar_solicitado()) {
            break;
        }
        registrar_ciclo(t_ciclo_us, t_ciclo_ant_us, periodo_us, esperou != pdTRUE);
        t_ciclo_ant_us = t_ciclo_us;

        if (s_cfg.gancho_ciclo != NULL) {
            s_cfg.gancho_ciclo();          /* só testes */
        }

        /* Intervalo REAL desde a última coleta (não os 500 ms nominais). */
        const int64_t agora_us     = esp_timer_get_time();
        const int64_t intervalo_us = agora_us - t_coleta_us;
        if (!roda_intervalo_valido(intervalo_us, periodo_ms)) {
            continue;   /* cedo demais: os pulsos continuam no contador do sensor */
        }

        uint32_t pulsos = 0;
        if (sensors_hall_pulsos_coletar(&pulsos) != ESP_OK) {
            stat_inc(&s_stats.falhas);
            ESP_LOGE(TAG, "falha ao coletar os pulsos do Hall");
            continue;
        }
        t_coleta_us = agora_us;

        const uint32_t intervalo_ms = (uint32_t)((intervalo_us + 500) / 1000);   /* arredonda */
        const float v_amostra = roda_velocidade_kmh(pulsos, intervalo_ms, circ, ppv);
        if (!roda_velocidade_plausivel(v_amostra)) {
            /* Defeito: descarta a amostra inteira (pulsos incluídos). */
            stat_inc(&s_stats.leituras_implausiveis);
            ESP_LOGW(TAG, "amostra descartada: %u pulsos em %u ms", (unsigned)pulsos, (unsigned)intervalo_ms);
        } else {
            pulsos_total += pulsos;
            roda_janela_adicionar(&janela, pulsos, intervalo_ms);
        }

        const float v = roda_janela_velocidade_kmh(&janela, circ, ppv);
        if (roda_velocidade_plausivel(v)) {
            v_valida = v;
        }

        if (bike_state_set_velocidade(v_valida, pulsos_total) != ESP_OK) {
            stat_inc(&s_stats.falhas);
            ESP_LOGE(TAG, "falha ao atualizar o bike_state");
        }

        /* Telemetria sem bloquear (timeout 0). Se esta task esperasse a fila
         * da Telemetria (prio 1), a medição de velocidade ficaria refém da
         * tarefa menos importante do sistema. */
        const amostra_roda_t a = {
            .t_us = agora_us, .velocidade_kmh = v_valida,
            .pulsos_total = pulsos_total, .intervalo_ms = intervalo_ms,
        };
        if (xQueueSend(s_cfg.fila_telemetria, &a, 0) != pdTRUE) {
            stat_inc(&s_stats.amostras_descartadas);
        }
    }

    xSemaphoreGive(s_sem_fim);
    vTaskDelete(NULL);
}

/* ============================================================================
 *  API
 * ========================================================================== */

esp_err_t task_roda_start(const task_roda_cfg_t *cfg)
{
    if (cfg == NULL || cfg->fila_telemetria == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint32_t periodo = (cfg->periodo_ms == 0U) ? RODA_PERIODO_MS : cfg->periodo_ms;
    if (periodo < RODA_PERIODO_MIN_MS || (periodo % portTICK_PERIOD_MS) != 0U) {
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
    s_stats   = (task_roda_stats_t){0};
    portEXIT_CRITICAL(&s_mux);

    s_cfg        = *cfg;
    s_periodo_ms = periodo;
    if (s_sem_fim == NULL) {
        s_sem_fim = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    }
    (void)xSemaphoreTake(s_sem_fim, 0);

    const TaskHandle_t h = xTaskCreateStatic(task_roda, "task_roda",
                                             sizeof(s_stack) / sizeof(s_stack[0]),
                                             NULL, PRIO_RODA, s_stack, &s_tcb);
    portENTER_CRITICAL(&s_mux);
    s_handle = h;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "iniciada (prio %d, periodo %u ms, janela %d amostras, roda %d mm)",
             PRIO_RODA, (unsigned)periodo, CONFIG_BIKE_RODA_JANELA_AMOSTRAS,
             CONFIG_BIKE_RODA_CIRCUNFERENCIA_MM);
    return ESP_OK;
}

esp_err_t task_roda_stop(void)
{
    portENTER_CRITICAL(&s_mux);
    if (!s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_STATE;
    }
    s_parar = true;
    portEXIT_CRITICAL(&s_mux);

    /* A task só nota o pedido ao acordar (até 1 período); o gancho de teste
     * pode alongar o ciclo: prazo = 3 períodos + folga. */
    const TickType_t prazo = MS_PARA_TICKS_CEIL(3U * s_periodo_ms + 200U);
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

esp_err_t task_roda_stats_obter(task_roda_stats_t *stats)
{
    if (stats == NULL) { return ESP_ERR_INVALID_ARG; }
    portENTER_CRITICAL(&s_mux);
    *stats = s_stats;      /* cópia consistente: tudo sob o mesmo lock */
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

uint32_t task_roda_stack_livre_bytes(void)
{
    portENTER_CRITICAL(&s_mux);
    const TaskHandle_t h = s_handle;
    portEXIT_CRITICAL(&s_mux);
    return (h == NULL) ? 0U : (uint32_t)uxTaskGetStackHighWaterMark(h);
}