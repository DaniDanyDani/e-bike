/*
 * ============================================================================
 *  task_inclinacao.h  -  Task Inclinação (prioridade 2)
 * ============================================================================
 *  PAPEL: a cada INCLINACAO_PERIODO_MS, lê o KY-020, filtra o ruído por
 *  contagem de amostras, atualiza o bike_state e avisa a Assistência quando
 *  o estado MUDA.
 *
 *  COM QUEM SE COMUNICA
 *   Entrada : sensors_inclinacao_ler_bruto() (polling)
 *   Saída   : bike_state (mutex) e fila_eventos (evento_t)
 *   NÃO toca em atuadores: reportar != decidir.
 * ============================================================================
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "tasks_eventos.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    QueueHandle_t fila_eventos;   /* itens de EVENTO_ITEM_SIZE             */
    uint32_t      periodo_ms;     /* 0 = INCLINACAO_PERIODO_MS; múltiplo do tick */
} task_inclinacao_cfg_t;

typedef struct {
    uint32_t ciclos;
    uint32_t ciclos_atrasados;    /* xTaskDelayUntil não precisou esperar */
    uint32_t transicoes;          /* mudanças de estado confirmadas       */
    uint32_t eventos_descartados; /* fila de eventos cheia                */
    uint32_t falhas;              /* leituras/gravações que falharam      */
} task_inclinacao_stats_t;

esp_err_t task_inclinacao_start(const task_inclinacao_cfg_t *cfg);
esp_err_t task_inclinacao_stop(void);
esp_err_t task_inclinacao_stats_obter(task_inclinacao_stats_t *stats);
uint32_t  task_inclinacao_stack_livre_bytes(void);

/** Regra PURA: houve mudança de estado? Em caso afirmativo preenche *evento
 *  (false->true = EVT_INCLINACAO_PERIGOSA, true->false = EVT_INCLINACAO_NORMAL)
 *  e devolve true. Sem mudança devolve false e não toca em *evento. */
bool task_inclinacao_transicao(bool anterior, bool atual, evento_tipo_t *evento);

#ifdef __cplusplus
}
#endif