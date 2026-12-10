/*
 * ============================================================================
 *  task_telemetria.c  -  Formatação da linha + Task Telemetria
 * ============================================================================
 *  FLUXO DE CADA CICLO (a cada 1 s, com xTaskDelayUntil)
 *   1. Esvazia a fila de amostras da Roda (sem bloquear).
 *   2. Tira um snapshot do bike_state (se falhar, não emite).
 *   3. Agrega, formata e entrega ao escritor.
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bike_state.h"
#include "task_telemetria.h"
#include "tasks_amostras.h"
#include "tasks_config.h"

/* Níveis de log: LOGI = start; LOGW = linha descartada por tamanho (não deve
 * ocorrer); LOGE = falta de estado, UMA VEZ por sequência. A própria linha de
 * telemetria NÃO é log: sai pelo escritor, sem prefixo de nível/tempo. */
static const char *TAG = "task_telemetria";

_Static_assert((TELEMETRIA_PERIODO_MS % portTICK_PERIOD_MS) == 0U, "periodo deve ser multiplo do tick");
_Static_assert(TELEMETRIA_PERIODO_MIN_MS > portTICK_PERIOD_MS, "minimo deve ser maior que 1 tick (0 significa padrao)");
_Static_assert(FILA_TELEMETRIA_LEN <= TELEMETRIA_AMOSTRAS_MAX, "a fila da Roda nao cabe no lote lido por ciclo");

/* ============================================================================
 *  Lógica PURA
 * ========================================================================== */

telemetria_agregado_t telemetria_agregar(const amostra_roda_t *amostras, size_t n)
{
    telemetria_agregado_t r = { .n = 0, .vel_media_kmh = 0.0f, .vel_max_kmh = 0.0f };
    if (amostras == NULL || n == 0U) {
        return r;
    }

    float    soma_v = 0.0f, soma_vdt = 0.0f, soma_dt = 0.0f, maximo = 0.0f;
    uint32_t validas = 0;
    for (size_t i = 0; i < n; i++) {
        const float v = amostras[i].velocidade_kmh;
        /* isfinite descarta NaN e infinito; a segunda condição, negativos. */
        if (!isfinite(v) || v < 0.0f) {
            continue;
        }
        const float dt = (float)amostras[i].intervalo_ms;
        validas++;
        soma_v   += v;
        soma_vdt += v * dt;
        soma_dt  += dt;
        if (v > maximo) { maximo = v; }
    }
    if (validas == 0U) {
        return r;
    }
    r.n = validas;
    /* Média PONDERADA pelo tempo: uma amostra que cobriu 500 ms pesa mais que
     * uma de 100 ms (ex.: ciclo atrasado). Sem intervalos, média simples. */
    r.vel_media_kmh = (soma_dt > 0.0f) ? (soma_vdt / soma_dt) : (soma_v / (float)validas);
    r.vel_max_kmh   = maximo;
    return r;
}

int telemetria_formatar_linha(char *buf, size_t tamanho, int64_t t_ms,
                              const estado_bicicleta_t *e, const telemetria_agregado_t *a)
{
    if (buf == NULL || tamanho == 0U || e == NULL || a == NULL) {
        return -1;
    }
    /* snprintf NUNCA escreve além de 'tamanho' e devolve o comprimento que a
     * linha TERIA. Se for >= tamanho, houve truncamento: descartamos em vez de
     * enviar uma linha cortada. (sprintf, sem o 'n', estouraria o buffer.) */
    const int n = snprintf(buf, tamanho,
        "TEL t=%lld vel=%.1f vmed=%.1f vmax=%.1f n=%u pulsos=%u frenagens=%u "
        "freio=%d carreg=%d botao=%d assist=%d duty=%u incl=%d temp=%.1f",
        (long long)t_ms,
        (double)e->velocidade_kmh, (double)a->vel_media_kmh, (double)a->vel_max_kmh,
        (unsigned)a->n, (unsigned)e->pulsos_total, (unsigned)e->contador_frenagens,
        e->freio_acionado ? 1 : 0, e->carregador_ligado ? 1 : 0,
        e->assistencia_solicitada ? 1 : 0, e->assistencia_ativa ? 1 : 0,
        (unsigned)e->motor_duty_pct, e->inclinada ? 1 : 0,
        (double)e->temperatura_c);
    if (n < 0 || (size_t)n >= tamanho) {
        return -1;
    }
    return n;
}

/* ============================================================================
 *  Estado da task (alocação ESTÁTICA, como as outras)
 * ========================================================================== */

static StaticTask_t s_tcb;
static StackType_t  s_stack[STACK_TELEMETRIA_BYTES] __attribute__((aligned(portBYTE_ALIGNMENT)));
static StaticSemaphore_t s_sem_buf;
static SemaphoreHandle_t s_sem_fim = NULL;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool                    s_rodando = false;
static bool                    s_parar   = false;
static TaskHandle_t            s_handle  = NULL;
static task_telemetria_stats_t s_stats;
static task_telemetria_cfg_t   s_cfg;
static uint32_t                s_periodo_ms = TELEMETRIA_PERIODO_MS;

static void stat_add(uint32_t *campo, uint32_t v)
{
    portENTER_CRITICAL(&s_mux);
    *campo += v;
    portEXIT_CRITICAL(&s_mux);
}

static bool parar_solicitado(void)
{
    portENTER_CRITICAL(&s_mux);
    const bool p = s_parar;
    portEXIT_CRITICAL(&s_mux);
    return p;
}

/* Escritor padrão: a UART do console. UMA chamada de printf por linha, para
 * a linha não ser cortada ao meio por um log de outra task. Pode bloquear se
 * o buffer de transmissão estiver cheio, o que é aceitável: esta é a task de
 * menor prioridade e o período não acumula erro (xTaskDelayUntil). */
static void escritor_console(const char *linha, size_t tamanho, void *ctx)
{
    (void)ctx;
    printf("%.*s\n", (int)tamanho, linha);
}

/* ============================================================================
 *  A TASK
 * ========================================================================== */

static void task_telemetria(void *arg)
{
    (void)arg;
    const TickType_t periodo_ticks = pdMS_TO_TICKS(s_periodo_ms);
    const telemetria_escritor_t escrever = (s_cfg.escritor != NULL) ? s_cfg.escritor : escritor_console;

    amostra_roda_t amostras[TELEMETRIA_AMOSTRAS_MAX];
    char           linha[TELEMETRIA_LINHA_MAX];
    bool           em_falha = false;
    TickType_t     acordar = xTaskGetTickCount();

    for (;;) {
        /* Período fixo: a escrita na UART é lenta e variável. Com vTaskDelay,
         * o tempo de cada escrita se somaria ao período (drift); com
         * xTaskDelayUntil o relatório sai a cada 1 s cravado. */
        const BaseType_t esperou = xTaskDelayUntil(&acordar, periodo_ticks);
        if (parar_solicitado()) {
            break;
        }
        stat_add(&s_stats.ciclos, 1U);
        if (esperou != pdTRUE) { stat_add(&s_stats.ciclos_atrasados, 1U); }

        /* 1) Esvazia as amostras da Roda, sem bloquear. */
        size_t n = 0;
        while (n < TELEMETRIA_AMOSTRAS_MAX &&
               xQueueReceive(s_cfg.fila_telemetria, &amostras[n], 0) == pdTRUE) {
            n++;
        }
        stat_add(&s_stats.amostras_consumidas, (uint32_t)n);

        /* 2) Estado. Sem ele, não há o que relatar: não emite e conta. */
        estado_bicicleta_t estado;
        if (bike_state_snapshot(&estado) != ESP_OK) {
            stat_add(&s_stats.falhas, 1U);
            if (!em_falha) {
                ESP_LOGE(TAG, "bike_state indisponivel: nenhuma linha sera emitida");
                em_falha = true;
            }
            continue;
        }
        em_falha = false;

        /* 3) Agrega, formata e entrega. */
        const telemetria_agregado_t agg = telemetria_agregar(amostras, n);
        const int64_t t_ms = esp_timer_get_time() / 1000;
        const int len = telemetria_formatar_linha(linha, sizeof(linha), t_ms, &estado, &agg);
        if (len < 0) {
            stat_add(&s_stats.linhas_descartadas, 1U);
            ESP_LOGW(TAG, "linha nao coube no buffer: descartada");
            continue;
        }
        escrever(linha, (size_t)len, s_cfg.escritor_ctx);
        stat_add(&s_stats.linhas_enviadas, 1U);
    }

    xSemaphoreGive(s_sem_fim);
    vTaskDelete(NULL);
}

/* ============================================================================
 *  API
 * ========================================================================== */

esp_err_t task_telemetria_start(const task_telemetria_cfg_t *cfg)
{
    if (cfg == NULL || cfg->fila_telemetria == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint32_t periodo = (cfg->periodo_ms == 0U) ? TELEMETRIA_PERIODO_MS : cfg->periodo_ms;
    if (periodo < TELEMETRIA_PERIODO_MIN_MS || (periodo % portTICK_PERIOD_MS) != 0U) {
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
    s_stats   = (task_telemetria_stats_t){0};
    portEXIT_CRITICAL(&s_mux);

    s_cfg        = *cfg;
    s_periodo_ms = periodo;
    if (s_sem_fim == NULL) {
        s_sem_fim = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    }
    (void)xSemaphoreTake(s_sem_fim, 0);

    const TaskHandle_t h = xTaskCreateStatic(task_telemetria, "task_telemetria",
                                             sizeof(s_stack) / sizeof(s_stack[0]),
                                             NULL, PRIO_TELEMETRIA, s_stack, &s_tcb);
    portENTER_CRITICAL(&s_mux);
    s_handle = h;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "iniciada (prio %d, periodo %u ms)", PRIO_TELEMETRIA, (unsigned)periodo);
    return ESP_OK;
}

esp_err_t task_telemetria_stop(void)
{
    portENTER_CRITICAL(&s_mux);
    if (!s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_STATE;
    }
    s_parar = true;
    portEXIT_CRITICAL(&s_mux);

    const TickType_t prazo = MS_PARA_TICKS_CEIL(3U * s_periodo_ms + 300U);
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

esp_err_t task_telemetria_stats_obter(task_telemetria_stats_t *stats)
{
    if (stats == NULL) { return ESP_ERR_INVALID_ARG; }
    portENTER_CRITICAL(&s_mux);
    *stats = s_stats;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

uint32_t task_telemetria_stack_livre_bytes(void)
{
    portENTER_CRITICAL(&s_mux);
    const TaskHandle_t h = s_handle;
    portEXIT_CRITICAL(&s_mux);
    return (h == NULL) ? 0U : (uint32_t)uxTaskGetStackHighWaterMark(h);
}