/*
 * ============================================================================
 *  task_freio.c  -  Implementação da Task Freio
 * ============================================================================
 *  FLUXO DA TASK
 *   1. Bloqueia na fila da ISR, com timeout de FREIO_REAVALIAR_MS.
 *   2. Se chegou evento: espera o contato assentar e esvazia a fila.
 *   3. Relê o pino (a verdade), decide, aciona o relé, atualiza o estado
 *      e, se o freio mudou, avisa a Assistência.
 *   Sem busy-wait: a task só roda quando há evento ou o timeout vence.
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "actuators.h"
#include "bike_state.h"
#include "sensors_irq.h"
#include "task_freio.h"
#include "tasks_config.h"
#include "tasks_eventos.h"

/* Níveis de log:
 *   LOGI: frenagem iniciada/encerrada (raro, e é o que o aluno quer ver).
 *   LOGW: evento descartado por fila cheia (degradação, sistema segue).
 *   LOGE: falha de sensor/atuador/estado.
 *   (Reavaliações periódicas NÃO logam: 10 por segundo inundariam o terminal.) */
static const char *TAG = "task_freio";

/* ---------------------------------------------------------------------------
 * ALOCAÇÃO ESTÁTICA da task.
 *
 * xTaskCreate (dinâmica) pega TCB e pilha do heap; pode falhar com heap
 * fragmentado, depois de semanas ligado. xTaskCreateStatic usa os buffers
 * abaixo, reservados na compilação: a task nunca falha por falta de memória e
 * o consumo aparece no mapa de memória. Custo: o buffer existe mesmo com a
 * task parada, e o tamanho da pilha fica fixo no código.
 * O alinhamento da pilha segue a exigência do porte do FreeRTOS.
 * ------------------------------------------------------------------------- */
static StaticTask_t s_tcb;
static StackType_t  s_stack[STACK_FREIO_BYTES] __attribute__((aligned(portBYTE_ALIGNMENT)));

/* Semáforo binário estático: a task o "dá" ao terminar; o stop o "toma". */
static StaticSemaphore_t s_sem_buf;
static SemaphoreHandle_t s_sem_fim = NULL;

/* Estado compartilhado entre a task e quem chama start/stop/stats. Protegido
 * por portMUX (seções de poucas atribuições, sem log dentro). */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool               s_rodando = false;
static bool               s_parar   = false;
static TaskHandle_t       s_handle  = NULL;
static task_freio_stats_t s_stats;
static task_freio_cfg_t   s_cfg;   /* escrito ANTES de criar a task; só lido depois */

/* ============================================================================
 *  Lógica PURA
 * ========================================================================== */

freio_acao_t task_freio_decidir(bool freio_acionado, bool carregador_ligado, float velocidade_kmh)
{
    /* "!(v >= min)": a forma negada também pega NaN (qualquer comparação com
     * NaN é falsa): uma velocidade inválida conta como parado = seguro. */
    const bool velocidade_ok = (velocidade_kmh >= VELOCIDADE_MIN_REGEN_KMH);

    if (freio_acionado && velocidade_ok && !carregador_ligado) {
        return FREIO_ACAO_LIGAR_CARREGADOR;
    }
    if (carregador_ligado && (!freio_acionado || !velocidade_ok)) {
        return FREIO_ACAO_DESLIGAR_CARREGADOR;
    }
    return FREIO_ACAO_NENHUMA;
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

/* Envia à Assistência SEM bloquear (timeout 0).
 * Se esta task (prio 4) esperasse a fila de uma task de prio 3, a prioridade
 * ficaria invertida: o freio travado atrás da assistência. Fila cheia =
 * descarta, conta e avisa. A reavaliação periódica mantém o estado correto. */
static void enviar_evento(evento_tipo_t tipo)
{
    const evento_t e = { .tipo = tipo, .t_us = esp_timer_get_time() };
    if (xQueueSend(s_cfg.fila_eventos, &e, 0) != pdTRUE) {
        stat_inc(&s_stats.eventos_descartados);
        ESP_LOGW(TAG, "fila de eventos cheia: evento %d descartado", (int)tipo);
    }
}

/* Uma avaliação completa: lê, decide, age, registra. */
static void avaliar(bool *freio_anterior)
{
    stat_inc(&s_stats.reavaliacoes);

    bool acionado = false;
    if (sensors_freio_acionado(&acionado) != ESP_OK) {
        /* Sem leitura confiável do freio: não age e mantém o estado. */
        stat_inc(&s_stats.falhas);
        ESP_LOGE(TAG, "falha ao ler o pino do freio");
        return;
    }

    bool carregador = false;
    if (actuators_carregador_esta_ligado(&carregador) != ESP_OK) {
        stat_inc(&s_stats.falhas);
        ESP_LOGE(TAG, "falha ao ler o estado do carregador");
        return;
    }

    /* Se o bike_state estiver indisponível (timeout do mutex), a velocidade
     * assumida é 0: o carregador NÃO liga. Falhar para o lado seguro. */
    estado_bicicleta_t est = {0};
    const bool snap_ok = (bike_state_snapshot(&est) == ESP_OK);
    const float velocidade = snap_ok ? est.velocidade_kmh : 0.0f;
    if (!snap_ok) {
        stat_inc(&s_stats.falhas);
    }

    const freio_acao_t acao = task_freio_decidir(acionado, carregador, velocidade);
    if (acao != FREIO_ACAO_NENHUMA) {
        const bool ligar = (acao == FREIO_ACAO_LIGAR_CARREGADOR);
        if (actuators_carregador_set(ligar) != ESP_OK) {
            stat_inc(&s_stats.falhas);
            ESP_LOGE(TAG, "falha ao acionar o carregador");
        }
        /* Relê o relé: registramos o que o hardware REALMENTE está fazendo. */
        if (actuators_carregador_esta_ligado(&carregador) != ESP_OK) {
            stat_inc(&s_stats.falhas);
        }
    }

    /* Só escreve no estado se algo mudou (poupa o mutex a cada 100 ms). */
    if (!snap_ok || est.freio_acionado != acionado || est.carregador_ligado != carregador) {
        if (bike_state_set_freio(acionado, carregador) != ESP_OK) {
            stat_inc(&s_stats.falhas);
            ESP_LOGE(TAG, "falha ao atualizar o bike_state");
        }
    }

    /* Transição do freio: contagem e aviso à Assistência. O relé já foi
     * ajustado ACIMA, então o evento só chega depois da ação. */
    if (acionado != *freio_anterior) {
        *freio_anterior = acionado;
        if (acionado) {
            if (bike_state_incrementar_frenagens() != ESP_OK) {
                stat_inc(&s_stats.falhas);
            }
            stat_inc(&s_stats.frenagens);
            ESP_LOGI(TAG, "freio ACIONADO (%.1f km/h, carregador %s)",
                     (double)velocidade, carregador ? "ligado" : "desligado");
            enviar_evento(EVT_FREIO_ACIONADO);
        } else {
            ESP_LOGI(TAG, "freio solto");
            enviar_evento(EVT_FREIO_SOLTO);
        }
    }
}

/* ============================================================================
 *  A TASK
 * ========================================================================== */

static void task_freio(void *arg)
{
    (void)arg;
    bool freio_anterior = false;
    sensors_evt_t evt;

    for (;;) {
        /* xQueueReceive com timeout: a task fica BLOQUEADA (sem consumir CPU)
         * até chegar evento ou vencer FREIO_REAVALIAR_MS. A alternativa errada
         * seria um laço lendo o pino sem parar (busy-wait): a Task Freio, de
         * prioridade 4, nunca cederia a CPU e a IDLE não rodaria (watchdog). */
        const BaseType_t recebeu = xQueueReceive(s_cfg.fila_freio_isr, &evt,
                                                 pdMS_TO_TICKS(FREIO_REAVALIAR_MS));
        if (parar_solicitado()) {
            break;
        }

        if (recebeu == pdTRUE) {
            /* Espera o contato assentar (vTaskDelay bloqueia, não gira) e
             * ESVAZIA a fila: um só reler do pino cobre todos os ressaltos.
             * O reset vem ANTES da leitura: evento que chegar depois dele
             * será tratado no próximo ciclo, nenhum se perde. */
            vTaskDelay(MS_PARA_TICKS_CEIL(FREIO_ASSENTAR_MS));
            xQueueReset(s_cfg.fila_freio_isr);
        }
        avaliar(&freio_anterior);
    }

    /* Termina SOZINHA: apagar a task de fora poderia pegá-la segurando o
     * mutex do bike_state, deixando-o preso para sempre. */
    xSemaphoreGive(s_sem_fim);
    vTaskDelete(NULL);       /* NULL = esta própria task */
}

/* ============================================================================
 *  API
 * ========================================================================== */

esp_err_t task_freio_start(const task_freio_cfg_t *cfg)
{
    if (cfg == NULL || cfg->fila_freio_isr == NULL || cfg->fila_eventos == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_mux);
    if (s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "start chamado com a task ja rodando");
        return ESP_ERR_INVALID_STATE;
    }
    s_rodando = true;          /* reserva já: duas chamadas simultâneas não passam */
    s_parar   = false;
    s_stats   = (task_freio_stats_t){0};
    portEXIT_CRITICAL(&s_mux);

    s_cfg = *cfg;
    if (s_sem_fim == NULL) {
        s_sem_fim = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    }
    (void)xSemaphoreTake(s_sem_fim, 0);     /* esvazia sinal antigo */

    /* Só devolveria NULL se algum buffer fosse NULL: não há como faltar heap. */
    const TaskHandle_t h = xTaskCreateStatic(task_freio, "task_freio",
                                             sizeof(s_stack) / sizeof(s_stack[0]),
                                             NULL, PRIO_FREIO, s_stack, &s_tcb);
    portENTER_CRITICAL(&s_mux);
    s_handle = h;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "iniciada (prio %d, pilha %u bytes, reavalia a cada %u ms)",
             PRIO_FREIO, (unsigned)STACK_FREIO_BYTES, (unsigned)FREIO_REAVALIAR_MS);
    return ESP_OK;
}

esp_err_t task_freio_stop(void)
{
    portENTER_CRITICAL(&s_mux);
    if (!s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_STATE;
    }
    s_parar = true;
    portEXIT_CRITICAL(&s_mux);

    /* A task nota o pedido no próximo despertar (no máximo FREIO_REAVALIAR_MS)
     * e pode estar no meio de um assentamento: prazo = 3 ciclos + assentar. */
    const TickType_t prazo = MS_PARA_TICKS_CEIL(3U * FREIO_REAVALIAR_MS + FREIO_ASSENTAR_MS);
    if (xSemaphoreTake(s_sem_fim, prazo) != pdTRUE) {
        ESP_LOGE(TAG, "task nao terminou no prazo");
        return ESP_ERR_TIMEOUT;
    }
    /* A task já deu o sinal e está se apagando; a IDLE ainda precisa remover
     * seu bloco de controle. Reutilizar s_tcb/s_stack antes disso corromperia
     * o kernel: damos alguns ticks para a IDLE rodar. */
    vTaskDelay(MS_PARA_TICKS_CEIL(30U));

    portENTER_CRITICAL(&s_mux);
    s_rodando = false;
    s_handle  = NULL;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

esp_err_t task_freio_stats_obter(task_freio_stats_t *stats)
{
    if (stats == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_mux);
    *stats = s_stats;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

uint32_t task_freio_stack_livre_bytes(void)
{
    portENTER_CRITICAL(&s_mux);
    const TaskHandle_t h = s_handle;
    portEXIT_CRITICAL(&s_mux);
    /* Unidade: bytes no IDF (verifique se estranhar os números). */
    return (h == NULL) ? 0U : (uint32_t)uxTaskGetStackHighWaterMark(h);
}