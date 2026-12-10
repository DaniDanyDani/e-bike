/*
 * ============================================================================
 *  task_freio.h  -  API da Task Freio (prioridade 4)
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Trata o freio. Recebe os eventos da ISR do freio, aguarda o contato
 *    assentar, relê o pino, liga ou desliga o carregador regenerativo,
 *    atualiza o bike_state e avisa a Task Assistência das transições do
 *    freio. É a única task que comanda o relé do carregador; não altera o
 *    motor, que pertence exclusivamente à Task Assistência.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Task `task_freio` (prioridade `PRIO_FREIO` = 4, pilha
 *    `STACK_FREIO_BYTES` = 3072 bytes), criada por `task_freio_start`.
 *
 *  RECURSOS COMPARTILHADOS (detalhes em task_freio.c)
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *  | Recurso                 | Tipo               | Quem escreve                  | Quem lê                        | Proteção                  |
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *  | `fila_freio_isr`        | fila (*queue*) de  | ISR do freio (sensors_irq.c)  | Task Freio                     | primitiva do FreeRTOS     |
 *  |                         | `sensors_evt_t`    |                               |                                |                           |
 *  | `fila_eventos`          | fila de `evento_t` | Task Freio, Task Inclinação   | Task Assistência               | primitiva do FreeRTOS     |
 *  | bike_state              | estado da          | Task Freio (freio,            | Task Freio (velocidade) e      | exclusão mútua (*mutex*)  |
 *  |                         | bicicleta          | carregador, frenagens)        | demais tasks                   | do bike_state             |
 *  | estatísticas e controle | `static`           | Task Freio e chamador da API  | Task Freio e chamador da API   | seção crítica `portMUX`   |
 *  | semáforo de parada      | semáforo binário   | Task Freio (`give` ao sair)   | `task_freio_stop` (`take`)     | primitiva do FreeRTOS     |
 *  | relé do carregador      | atuador (GPIO)     | Task Freio (dona única)       | Task Freio                     | dono único                |
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Entrada : `fila_freio_isr` (`sensors_evt_t`, enviada pela ISR do freio).
 *    Saída   : `fila_eventos` (`evento_t`, lida pela Task Assistência).
 *    Estado  : bike_state (mutex) e actuators (relé do carregador).
 *    Chamadores da API (obtidos por busca): main.c (`app_main`,
 *    `imprimir_diagnostico`) e os testes do componente.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    Nenhuma função desta API pode ser chamada de ISR. `task_freio_start` e
 *    `task_freio_stop` não devem executar de forma concorrente entre si.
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

/* ---------------------------------------------------------------------------
 * Configuração da task. Copiada por `task_freio_start`; as filas pertencem
 * ao chamador (criadas em `app_main` ou na fixture de teste) e devem existir
 * enquanto a task executar.
 * ------------------------------------------------------------------------- */
typedef struct {
    QueueHandle_t fila_freio_isr;   /* itens de SENSORS_EVT_ITEM_SIZE */
    QueueHandle_t fila_eventos;     /* itens de EVENTO_ITEM_SIZE      */
} task_freio_cfg_t;

/* ---------------------------------------------------------------------------
 * Estatísticas da task, zeradas em `task_freio_start`. Escritas pela task
 * sob a seção crítica `s_mux` (task_freio.c); lidas por
 * `task_freio_stats_obter`.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint32_t reavaliacoes;          /* ciclos de avaliação executados          */
    uint32_t frenagens;             /* transições para "freio acionado"        */
    uint32_t eventos_descartados;   /* fila de eventos cheia                   */
    uint32_t falhas;                /* erros de sensor/atuador/estado          */
} task_freio_stats_t;

/* Ação sobre o carregador decidida por `task_freio_decidir`. */
typedef enum {
    FREIO_ACAO_NENHUMA = 0,
    FREIO_ACAO_LIGAR_CARREGADOR,
    FREIO_ACAO_DESLIGAR_CARREGADOR,
} freio_acao_t;

/**
 * @brief Cria a Task Freio com alocação estática.
 *
 * @param cfg Configuração (pertence ao chamador; copiada). As duas filas são
 *            obrigatórias.
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_ARG se `cfg` ou alguma fila for
 *         NULL; ESP_ERR_INVALID_STATE se a task já estiver em execução.
 *
 * @par Contexto de execução
 * Qualquer task (em produção, `app_main`). Não bloqueia. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_mux` (`portMUX`) para `s_rodando`, `s_parar`, `s_stats`, `s_handle`.
 */
esp_err_t task_freio_start(const task_freio_cfg_t *cfg);

/**
 * @brief Solicita o término da Task Freio e aguarda a confirmação.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se a task não estiver em
 *         execução; ESP_ERR_TIMEOUT se a task não terminar no prazo
 *         (3 x `FREIO_REAVALIAR_MS` + `FREIO_ASSENTAR_MS`).
 *
 * @par Contexto de execução
 * Qualquer task. Bloqueante: até o prazo acima mais 30 ms. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_mux` (`portMUX`); semáforo de parada `s_sem_fim`, dado pela task.
 */
esp_err_t task_freio_stop(void);

/**
 * @brief Copia as estatísticas da task.
 *
 * @param stats Destino (pertence ao chamador).
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `stats` for NULL.
 *
 * @par Contexto de execução
 * Qualquer task. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_stats` sob `s_mux` (`portMUX`); escrito pela Task Freio.
 */
esp_err_t task_freio_stats_obter(task_freio_stats_t *stats);

/**
 * @brief Devolve a menor sobra de pilha já observada da task, em bytes.
 *
 * @return Sobra mínima em bytes; 0 se a task não existir.
 *
 * @par Contexto de execução
 * Qualquer task. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_handle` sob `s_mux` (`portMUX`).
 */
uint32_t task_freio_stack_livre_bytes(void);

/**
 * @brief Decide a ação sobre o carregador (função pura: sem hardware e sem estado).
 *
 * Tabela de decisão:
 * - freio acionado, velocidade >= mínimo, carregador desligado -> LIGAR;
 * - freio acionado, velocidade <  mínimo, carregador ligado    -> DESLIGAR;
 * - freio solto, carregador ligado                             -> DESLIGAR;
 * - demais casos                                               -> NENHUMA.
 * O mínimo é `VELOCIDADE_MIN_REGEN_KMH` (5 km/h). Velocidade NaN é tratada
 * como veículo parado.
 *
 * @param freio_acionado    Estado atual do freio (lido do pino).
 * @param carregador_ligado Estado atual do relé do carregador.
 * @param velocidade_kmh    Velocidade atual, em km/h.
 * @return Ação a executar.
 *
 * @par Contexto de execução
 * Qualquer contexto; não bloqueia e não acessa recursos. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
freio_acao_t task_freio_decidir(bool freio_acionado, bool carregador_ligado, float velocidade_kmh);

#ifdef __cplusplus
}
#endif
