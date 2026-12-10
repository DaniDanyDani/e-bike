/*
 * ============================================================================
 *  task_freio.h  -  Task Freio (prioridade 4)
 * ============================================================================
 *  PAPEL: reage ao freio. Recebe eventos da ISR, espera o contato assentar,
 *  relê o pino, liga/desliga o carregador, atualiza o bike_state e avisa a
 *  Task Assistência.
 *
 *  COM QUEM SE COMUNICA
 *   Entrada : fila_freio_isr  (sensors_evt_t, enviada pela ISR)
 *   Saída   : fila_eventos    (evento_t, lida pela Assistência)
 *   Estado  : bike_state (mutex) e actuators (relé do carregador)
 *   NÃO toca no motor: o motor é só da Assistência.
 * ============================================================================
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    QueueHandle_t fila_freio_isr;   /* itens de SENSORS_EVT_ITEM_SIZE */
    QueueHandle_t fila_eventos;     /* itens de EVENTO_ITEM_SIZE      */
} task_freio_cfg_t;

typedef struct {
    uint32_t reavaliacoes;          /* ciclos de avaliação executados          */
    uint32_t frenagens;             /* transições para "freio acionado"        */
    uint32_t eventos_descartados;   /* fila de eventos cheia                   */
    uint32_t falhas;                /* erros de sensor/atuador/estado          */
} task_freio_stats_t;

typedef enum {
    FREIO_ACAO_NENHUMA = 0,
    FREIO_ACAO_LIGAR_CARREGADOR,
    FREIO_ACAO_DESLIGAR_CARREGADOR,
} freio_acao_t;

/** Cria a task (alocação ESTÁTICA). ESP_ERR_INVALID_ARG se cfg ou alguma fila
 *  for NULL; ESP_ERR_INVALID_STATE se já estiver rodando. */
esp_err_t task_freio_start(const task_freio_cfg_t *cfg);

/** Pede à task que termine e espera. ESP_ERR_INVALID_STATE se não estiver
 *  rodando; ESP_ERR_TIMEOUT se ela não terminar no prazo. */
esp_err_t task_freio_stop(void);

esp_err_t task_freio_stats_obter(task_freio_stats_t *stats);

/** Menor sobra de pilha já observada, em bytes (0 se a task não existe). */
uint32_t task_freio_stack_livre_bytes(void);

/** Regra de decisão, PURA (sem hardware, sem estado):
 *  - freio acionado, velocidade >= mínimo, carregador desligado -> LIGAR
 *  - freio acionado, velocidade <  mínimo, carregador ligado    -> DESLIGAR
 *  - freio solto, carregador ligado                             -> DESLIGAR
 *  - nos demais casos                                           -> NENHUMA
 *  Velocidade NaN conta como "parado". */
freio_acao_t task_freio_decidir(bool freio_acionado, bool carregador_ligado, float velocidade_kmh);

#ifdef __cplusplus
}
#endif