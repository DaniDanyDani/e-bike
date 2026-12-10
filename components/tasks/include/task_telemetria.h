/*
 * ============================================================================
 *  task_telemetria.h  -  API da Task Telemetria (prioridade 1) e funções
 *                        puras de agregação e formatação
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    A cada `TELEMETRIA_PERIODO_MS` (1000 ms), combina o estado da
 *    bicicleta com as amostras da Task Roda e escreve uma linha de texto no
 *    destino configurado (escritor). Não comanda nenhum atuador.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Task `task_telemetria` (prioridade `PRIO_TELEMETRIA` = 1, pilha
 *    `STACK_TELEMETRIA_BYTES` = 4096 bytes), criada por
 *    `task_telemetria_start`. As funções puras (`telemetria_*`) executam em
 *    qualquer contexto.
 *
 *  RECURSOS COMPARTILHADOS (detalhes em task_telemetria.c)
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *  | Recurso                 | Tipo               | Quem escreve                  | Quem lê                        | Proteção                  |
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *  | `fila_telemetria`       | fila (*queue*) de  | Task Roda                     | Task Telemetria                | primitiva do FreeRTOS     |
 *  |                         | `amostra_roda_t`   |                               |                                |                           |
 *  | bike_state              | estado da          | demais tasks                  | Task Telemetria (snapshot)     | exclusão mútua (*mutex*)  |
 *  |                         | bicicleta          |                               |                                | do bike_state             |
 *  | estatísticas e controle | `static`           | Task Telemetria e chamador    | Task Telemetria e chamador     | seção crítica `portMUX`   |
 *  | semáforo de parada      | semáforo binário   | Task Telemetria (`give`)      | `task_telemetria_stop`         | primitiva do FreeRTOS     |
 *  | console (UART0)         | periférico         | Task Telemetria (escritor     | -                              | uma chamada de `printf`   |
 *  |                         |                    | padrão) e logs de outras tasks|                                | por linha                 |
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Entradas : bike_state (snapshot) e `fila_telemetria` (`amostra_roda_t`,
 *               produzida pela Task Roda).
 *    Saída    : o escritor (console/UART por padrão; injetável nos testes).
 *    Chamadores da API (obtidos por busca): main.c (`app_main`,
 *    `imprimir_diagnostico`) e os testes do componente.
 *
 *  FORMATO DA LINHA (pares chave=valor separados por espaço; a função de
 *  formatação não acrescenta '\n'; o escritor padrão acrescenta)
 *   TEL t=<ms> vel=<km/h> vmed=<km/h> vmax=<km/h> n=<amostras> pulsos=<n>
 *       frenagens=<n> freio=<0|1> carreg=<0|1> botao=<0|1> assist=<0|1>
 *       duty=<%> incl=<0|1> temp=<graus C>
 *   t      : ms desde a partida (lacunas indicam ciclos sem estado)
 *   vel    : velocidade instantânea (bike_state)
 *   vmed   : média ponderada pelo tempo das amostras do último ciclo
 *   vmax   : máximo das amostras do último ciclo
 *   n      : amostras válidas usadas em vmed e vmax (0 = a Roda não enviou)
 *   assist : 1 = motor efetivamente ligado; botao: botão do guidão
 *            pressionado
 *   Valores em ponto flutuante com uma casa decimal.
 *
 *  SIMBÓLICO VERSUS HARDWARE REAL
 *    Aqui o destino é a UART do console. Em um sistema real seria MQTT ou
 *    BLE (o escritor é o ponto de substituição), com armazenamento
 *    temporário enquanto não houvesse conexão.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    As funções da API não podem ser chamadas de ISR.
 *    `task_telemetria_start` e `task_telemetria_stop` não devem executar de
 *    forma concorrente entre si.
 * ============================================================================
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "bike_state.h"
#include "tasks_amostras.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * Destino da linha de telemetria.
 *   `linha`  : texto sem '\n'; somente os `tamanho` primeiros bytes são
 *              garantidos (não se deve depender do terminador NUL).
 *   `tamanho`: comprimento da linha, em bytes.
 *   `ctx`    : `escritor_ctx` da configuração, repassado sem alteração.
 * Executa no contexto da Task Telemetria: pode demorar sem prejudicar o
 * período (que não acumula atraso), mas não deve bloquear indefinidamente.
 * ------------------------------------------------------------------------- */
typedef void (*telemetria_escritor_t)(const char *linha, size_t tamanho, void *ctx);

/* ---------------------------------------------------------------------------
 * Configuração da task. Copiada por `task_telemetria_start`; a fila e o
 * contexto do escritor pertencem ao chamador e devem existir enquanto a
 * task executar.
 *   `periodo_ms`: 0 seleciona `TELEMETRIA_PERIODO_MS`; caso contrário, deve
 *                 ser >= `TELEMETRIA_PERIODO_MIN_MS` e múltiplo do tique.
 *   `escritor`  : NULL seleciona o console (UART0).
 * ------------------------------------------------------------------------- */
typedef struct {
    QueueHandle_t         fila_telemetria;  /* itens de AMOSTRA_RODA_ITEM_SIZE        */
    uint32_t              periodo_ms;       /* 0 = TELEMETRIA_PERIODO_MS; múltiplo do tick */
    telemetria_escritor_t escritor;         /* NULL = console (UART0)                  */
    void                 *escritor_ctx;     /* repassado ao escritor                   */
} task_telemetria_cfg_t;

/* ---------------------------------------------------------------------------
 * Estatísticas da task, zeradas em `task_telemetria_start`. Escritas pela
 * task sob a seção crítica `s_mux` (task_telemetria.c); lidas por
 * `task_telemetria_stats_obter`.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint32_t ciclos;              /* ciclos executados                           */
    uint32_t ciclos_atrasados;    /* xTaskDelayUntil não precisou esperar        */
    uint32_t linhas_enviadas;     /* linhas entregues ao escritor                */
    uint32_t linhas_descartadas;  /* linha não coube no buffer                   */
    uint32_t amostras_consumidas; /* amostras lidas da fila da Roda              */
    uint32_t falhas;              /* ciclos sem estado disponível                */
} task_telemetria_stats_t;

/** Estatísticas das amostras da Roda em um ciclo (velocidades em km/h). */
typedef struct {
    uint32_t n;                   /* amostras válidas usadas                     */
    float    vel_media_kmh;       /* média ponderada pelo tempo                  */
    float    vel_max_kmh;         /* maior velocidade entre as amostras válidas  */
} telemetria_agregado_t;

/**
 * @brief Valida a configuração, zera as estatísticas e cria a Task Telemetria.
 *
 * @param cfg Configuração (pertence ao chamador; copiada).
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `cfg` ou a fila for NULL, ou se o
 *         período for menor que `TELEMETRIA_PERIODO_MIN_MS` ou não múltiplo
 *         do tique; ESP_ERR_INVALID_STATE se a task já estiver em execução.
 *
 * @par Contexto de execução
 * Qualquer task (em produção, `app_main`). Não bloqueia. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_mux` (`portMUX`) para o estado de controle e as estatísticas.
 */
esp_err_t task_telemetria_start(const task_telemetria_cfg_t *cfg);

/**
 * @brief Solicita o término da Task Telemetria e aguarda a confirmação.
 *
 * @return ESP_OK; ESP_ERR_INVALID_STATE se a task não estiver em execução;
 *         ESP_ERR_TIMEOUT se não terminar em 3 períodos + 300 ms.
 *
 * @par Contexto de execução
 * Qualquer task. Bloqueante: até o prazo acima mais 30 ms. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_mux` (`portMUX`); semáforo de parada `s_sem_fim`, dado pela task.
 */
esp_err_t task_telemetria_stop(void);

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
esp_err_t task_telemetria_stats_obter(task_telemetria_stats_t *stats);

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
uint32_t  task_telemetria_stack_livre_bytes(void);

/* ---------------------------- lógica pura --------------------------------- */

/**
 * @brief Calcula a média ponderada pelo intervalo e o máximo das amostras.
 *
 * Amostras com velocidade NaN, infinita ou negativa são ignoradas. Sem
 * amostras válidas, todos os campos valem zero. Se a soma dos intervalos
 * for 0, usa a média simples.
 *
 * @param amostras Vetor de amostras (somente leitura; pertence ao chamador).
 * @param n        Número de amostras no vetor.
 * @return Agregado (n, média e máximo, em km/h).
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
telemetria_agregado_t telemetria_agregar(const amostra_roda_t *amostras, size_t n);

/**
 * @brief Formata a linha de telemetria em `buf`, sem nunca exceder `tamanho`.
 *
 * @param buf      Buffer de destino (pertence ao chamador).
 * @param tamanho  Capacidade de `buf`, em bytes (inclui o NUL).
 * @param t_ms     Instante, em ms desde a partida.
 * @param estado   Estado da bicicleta (somente leitura).
 * @param agregado Agregado das amostras (somente leitura).
 * @return Comprimento da linha (sem o NUL); -1 se algum ponteiro for NULL,
 *         se `tamanho` = 0 ou se a linha não couber.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
int telemetria_formatar_linha(char *buf, size_t tamanho, int64_t t_ms, const estado_bicicleta_t *estado, const telemetria_agregado_t *agregado);

#ifdef __cplusplus
}
#endif
