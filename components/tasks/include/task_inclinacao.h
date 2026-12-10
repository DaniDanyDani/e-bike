/*
 * ============================================================================
 *  task_inclinacao.h  -  API da Task Inclinação (prioridade 2)
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    A cada `INCLINACAO_PERIODO_MS` (200 ms), lê o sensor de inclinação
 *    KY-020, filtra o ruído por contagem de leituras iguais, atualiza o
 *    bike_state e avisa a Task Assistência quando o estado confirmado muda.
 *    Não comanda atuadores: apenas reporta; a decisão cabe à Assistência.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Task `task_inclinacao` (prioridade `PRIO_INCLINACAO` = 2, pilha
 *    `STACK_INCLINACAO_BYTES` = 3072 bytes), criada por
 *    `task_inclinacao_start`.
 *
 *  RECURSOS COMPARTILHADOS (detalhes em task_inclinacao.c)
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *  | Recurso                 | Tipo               | Quem escreve                  | Quem lê                        | Proteção                  |
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *  | `fila_eventos`          | fila (*queue*) de  | Task Inclinação, Task Freio   | Task Assistência               | primitiva do FreeRTOS     |
 *  |                         | `evento_t`         |                               |                                |                           |
 *  | bike_state              | estado da          | Task Inclinação (inclinada)   | demais tasks                   | exclusão mútua (*mutex*)  |
 *  |                         | bicicleta          |                               |                                | do bike_state             |
 *  | estatísticas e controle | `static`           | Task Inclinação e chamador    | Task Inclinação e chamador     | seção crítica `portMUX`   |
 *  | semáforo de parada      | semáforo binário   | Task Inclinação (`give`)      | `task_inclinacao_stop`         | primitiva do FreeRTOS     |
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Entrada : `sensors_inclinacao_ler_bruto` (consulta periódica,
 *              *polling*).
 *    Saída   : bike_state (`bike_state_set_inclinada`) e `fila_eventos`
 *              (`evento_t`).
 *    Chamadores da API (obtidos por busca): main.c (`app_main`,
 *    `imprimir_diagnostico`) e os testes do componente.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    As funções da API não podem ser chamadas de ISR.
 *    `task_inclinacao_start` e `task_inclinacao_stop` não devem executar de
 *    forma concorrente entre si.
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

/* ---------------------------------------------------------------------------
 * Configuração da task. Copiada por `task_inclinacao_start`; a fila
 * pertence ao chamador e deve existir enquanto a task executar.
 *   `periodo_ms`: 0 seleciona `INCLINACAO_PERIODO_MS`; caso contrário, deve
 *                 ser >= `INCLINACAO_PERIODO_MIN_MS` e múltiplo do tique.
 * ------------------------------------------------------------------------- */
typedef struct {
    QueueHandle_t fila_eventos;   /* itens de EVENTO_ITEM_SIZE             */
    uint32_t      periodo_ms;     /* 0 = INCLINACAO_PERIODO_MS; múltiplo do tick */
} task_inclinacao_cfg_t;

/* ---------------------------------------------------------------------------
 * Estatísticas da task, zeradas em `task_inclinacao_start`. Escritas pela
 * task sob a seção crítica `s_mux` (task_inclinacao.c); lidas por
 * `task_inclinacao_stats_obter`.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint32_t ciclos;              /* ciclos executados                    */
    uint32_t ciclos_atrasados;    /* xTaskDelayUntil não precisou esperar */
    uint32_t transicoes;          /* mudanças de estado confirmadas       */
    uint32_t eventos_descartados; /* fila de eventos cheia                */
    uint32_t falhas;              /* leituras/gravações que falharam      */
} task_inclinacao_stats_t;

/**
 * @brief Valida a configuração, zera as estatísticas e cria a Task Inclinação.
 *
 * @param cfg Configuração (pertence ao chamador; copiada).
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `cfg` ou a fila for NULL, ou se o
 *         período for menor que `INCLINACAO_PERIODO_MIN_MS` ou não múltiplo
 *         do tique; ESP_ERR_INVALID_STATE se a task já estiver em execução.
 *
 * @par Contexto de execução
 * Qualquer task (em produção, `app_main`). Não bloqueia. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_mux` (`portMUX`) para o estado de controle e as estatísticas.
 */
esp_err_t task_inclinacao_start(const task_inclinacao_cfg_t *cfg);

/**
 * @brief Solicita o término da Task Inclinação e aguarda a confirmação.
 *
 * @return ESP_OK; ESP_ERR_INVALID_STATE se a task não estiver em execução;
 *         ESP_ERR_TIMEOUT se não terminar em 3 períodos + 100 ms.
 *
 * @par Contexto de execução
 * Qualquer task. Bloqueante: até o prazo acima mais 30 ms. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_mux` (`portMUX`); semáforo de parada `s_sem_fim`, dado pela task.
 */
esp_err_t task_inclinacao_stop(void);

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
 * `s_stats` sob `s_mux` (`portMUX`).
 */
esp_err_t task_inclinacao_stats_obter(task_inclinacao_stats_t *stats);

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
uint32_t  task_inclinacao_stack_livre_bytes(void);

/**
 * @brief Detecta mudança do estado confirmado e indica o evento correspondente (função pura).
 *
 * false -> true gera `EVT_INCLINACAO_PERIGOSA`; true -> false gera
 * `EVT_INCLINACAO_NORMAL`. Sem mudança, ou com `evento` NULL, devolve false
 * e não altera `*evento`.
 *
 * @param anterior Estado confirmado anterior.
 * @param atual    Estado confirmado atual.
 * @param evento   Destino do tipo de evento (pertence ao chamador).
 * @return true se houve mudança e `*evento` foi preenchido.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
bool task_inclinacao_transicao(bool anterior, bool atual, evento_tipo_t *evento);

#ifdef __cplusplus
}
#endif
