/*
 * ============================================================================
 *  task_roda.h  -  API da Task Roda (prioridade 3) e funções puras do
 *                  cálculo de velocidade
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    A cada `RODA_PERIODO_MS` (500 ms), coleta os pulsos do Hall, calcula a
 *    velocidade com janela móvel, grava a velocidade e o odômetro no
 *    bike_state e envia uma amostra à Task Telemetria. Não comanda nenhum
 *    atuador.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Task `task_roda` (prioridade `PRIO_RODA` = 3, pilha `STACK_RODA_BYTES`
 *    = 3072 bytes), criada por `task_roda_start`. As funções puras
 *    (`roda_*`) executam em qualquer contexto.
 *
 *  RECURSOS COMPARTILHADOS (detalhes em task_roda.c)
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *  | Recurso                 | Tipo               | Quem escreve                  | Quem lê                        | Proteção                  |
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *  | contador do Hall        | `uint32_t`         | ISR `isr_hall` (sensors_irq)  | Task Roda (coleta e zera)      | `portMUX` do sensors_irq  |
 *  | `fila_telemetria`       | fila (*queue*) de  | Task Roda                     | Task Telemetria                | primitiva do FreeRTOS     |
 *  |                         | `amostra_roda_t`   |                               |                                |                           |
 *  | bike_state              | estado da          | Task Roda (velocidade,        | demais tasks                   | exclusão mútua (*mutex*)  |
 *  |                         | bicicleta          | pulsos)                       |                                | do bike_state             |
 *  | estatísticas e controle | `static`           | Task Roda e chamador da API   | Task Roda e chamador da API    | seção crítica `portMUX`   |
 *  | semáforo de parada      | semáforo binário   | Task Roda (`give` ao sair)    | `task_roda_stop` (`take`)      | primitiva do FreeRTOS     |
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Entrada : contador do Hall (`sensors_hall_pulsos_coletar`, coleta
 *              atômica).
 *    Saída   : bike_state (`bike_state_set_velocidade`) e
 *              `fila_telemetria` (`amostra_roda_t`).
 *    Chamadores da API (obtidos por busca): main.c (`app_main`,
 *    `imprimir_diagnostico`) e os testes do componente.
 *
 *  TEMPORIZAÇÃO
 *    `xTaskDelayUntil`: período fixo, sem deriva acumulada (justificativa em
 *    task_roda.c).
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    As funções da API não podem ser chamadas de ISR. `task_roda_start` e
 *    `task_roda_stop` não devem executar de forma concorrente entre si.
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

/* Capacidade máxima da janela móvel, em coletas. Limita
 * `CONFIG_BIKE_RODA_JANELA_AMOSTRAS` (verificado por `_Static_assert` em
 * task_roda.c) e o argumento `tamanho` de `roda_janela_init`. */
#define RODA_JANELA_MAX   16U

/* ---------------------------------------------------------------------------
 * Configuração da task. Copiada por `task_roda_start`; a fila pertence ao
 * chamador e deve existir enquanto a task executar.
 *   `periodo_ms`  : 0 seleciona `RODA_PERIODO_MS`; caso contrário, deve ser
 *                   >= `RODA_PERIODO_MIN_MS` e múltiplo do tique.
 *   `gancho_ciclo`: função chamada pela task no início de cada ciclo, usada
 *                   somente pelos testes (por exemplo, para alongar o
 *                   ciclo). Deve ser NULL em produção.
 * ------------------------------------------------------------------------- */
typedef struct {
    QueueHandle_t fila_telemetria;   /* itens de AMOSTRA_RODA_ITEM_SIZE        */
    uint32_t      periodo_ms;        /* 0 = RODA_PERIODO_MS; múltiplo do tick  */
    void        (*gancho_ciclo)(void); /* somente testes: chamado a cada ciclo.
                                          Deve ser NULL em produção.           */
} task_roda_cfg_t;

/* ---------------------------------------------------------------------------
 * Estatísticas da task, zeradas em `task_roda_start`. Escritas pela task
 * sob a seção crítica `s_mux` (task_roda.c); lidas por
 * `task_roda_stats_obter`. Tempos em us (`esp_timer_get_time`).
 * ------------------------------------------------------------------------- */
typedef struct {
    uint32_t ciclos;                 /* ciclos iniciados                        */
    uint32_t ciclos_atrasados;       /* xTaskDelayUntil não precisou esperar    */
    uint32_t leituras_implausiveis;  /* amostras descartadas (> máx. plausível) */
    uint32_t amostras_descartadas;   /* fila de telemetria cheia                */
    uint32_t falhas;                 /* erros de sensor/estado                  */
    int64_t  t_primeiro_us;          /* início do 1º ciclo                      */
    int64_t  t_ultimo_us;            /* início do último ciclo                  */
    uint32_t desvio_max_us;          /* maior |período real - período nominal|  */
} task_roda_stats_t;

/* ---------------------------------------------------------------------------
 * Janela móvel de pulsos e intervalos (estrutura pura, sem alocação), usada
 * como buffer circular. Pertence a quem a declara: na task, é variável
 * local de `task_roda`, sem compartilhamento.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint32_t pulsos[RODA_JANELA_MAX];
    uint32_t intervalo_ms[RODA_JANELA_MAX];
    uint8_t  tamanho;       /* capacidade (1..RODA_JANELA_MAX)  */
    uint8_t  proximo;       /* posição da próxima escrita        */
    uint8_t  preenchidas;   /* quantas posições já têm dado      */
} roda_janela_t;

/**
 * @brief Valida a configuração, zera as estatísticas e cria a Task Roda.
 *
 * @param cfg Configuração (pertence ao chamador; copiada).
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `cfg` ou a fila for NULL, ou se o
 *         período for menor que `RODA_PERIODO_MIN_MS` ou não múltiplo do
 *         tique; ESP_ERR_INVALID_STATE se a task já estiver em execução.
 *
 * @par Contexto de execução
 * Qualquer task (em produção, `app_main`). Não bloqueia. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_mux` (`portMUX`) para o estado de controle e as estatísticas.
 */
esp_err_t task_roda_start(const task_roda_cfg_t *cfg);

/**
 * @brief Solicita o término da Task Roda e aguarda a confirmação.
 *
 * @return ESP_OK; ESP_ERR_INVALID_STATE se a task não estiver em execução;
 *         ESP_ERR_TIMEOUT se não terminar em 3 períodos + 200 ms.
 *
 * @par Contexto de execução
 * Qualquer task. Bloqueante: até o prazo acima mais 30 ms. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_mux` (`portMUX`); semáforo de parada `s_sem_fim`, dado pela task.
 */
esp_err_t task_roda_stop(void);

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
esp_err_t task_roda_stats_obter(task_roda_stats_t *stats);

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
uint32_t  task_roda_stack_livre_bytes(void);

/* ---------------------------- lógica pura --------------------------------- */

/**
 * @brief Converte pulsos em um intervalo na velocidade correspondente.
 *
 * km/h = (pulsos / pulsos_por_volta) x circunferência_mm / intervalo_ms x 3,6
 * (mm/ms equivale a m/s; multiplicado por 3,6 resulta em km/h).
 *
 * @param pulsos           Pulsos contados no intervalo.
 * @param intervalo_ms     Duração do intervalo, em ms.
 * @param circ_mm          Circunferência da roda, em mm.
 * @param pulsos_por_volta Pulsos por volta da roda.
 * @return Velocidade em km/h; NaN se `intervalo_ms` = 0, `circ_mm` <= 0 ou
 *         `pulsos_por_volta` <= 0.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
float roda_velocidade_kmh(uint32_t pulsos, uint32_t intervalo_ms, float circ_mm, float pulsos_por_volta);

/**
 * @brief Inicializa a janela vazia com a capacidade dada, limitada a 1..`RODA_JANELA_MAX`.
 *
 * @param j       Janela (pertence ao chamador); NULL é ignorado.
 * @param tamanho Capacidade desejada, em coletas.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (apenas `*j`).
 */
void  roda_janela_init(roda_janela_t *j, uint8_t tamanho);

/**
 * @brief Acrescenta uma coleta à janela, sobrescrevendo a mais antiga quando cheia.
 *
 * Coletas com intervalo 0 são ignoradas.
 *
 * @param j            Janela (pertence ao chamador); NULL é ignorado.
 * @param pulsos       Pulsos da coleta.
 * @param intervalo_ms Intervalo da coleta, em ms.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (apenas `*j`).
 */
void  roda_janela_adicionar(roda_janela_t *j, uint32_t pulsos, uint32_t intervalo_ms);

/**
 * @brief Calcula a velocidade da janela: soma dos pulsos sobre a soma dos intervalos.
 *
 * @param j                Janela (somente leitura).
 * @param circ_mm          Circunferência da roda, em mm.
 * @param pulsos_por_volta Pulsos por volta da roda.
 * @return Velocidade em km/h; 0 com a janela vazia (sem dados equivale a
 *         parado); NaN se `j` for NULL ou os parâmetros forem inválidos.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
float roda_janela_velocidade_kmh(const roda_janela_t *j, float circ_mm, float pulsos_por_volta);

/**
 * @brief Informa se a velocidade é plausível: 0 <= v <= `VELOCIDADE_MAX_PLAUSIVEL_KMH` (80 km/h).
 *
 * @param kmh Velocidade em km/h; NaN é implausível.
 * @return true se plausível.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
bool  roda_velocidade_plausivel(float kmh);

/**
 * @brief Informa se o intervalo atinge `RODA_INTERVALO_MIN_PCT` (50 %) do período.
 *
 * @param intervalo_us Intervalo real desde a última coleta, em us.
 * @param periodo_ms   Período nominal, em ms.
 * @return true se `intervalo_us` >= 50 % de `periodo_ms`.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
bool  roda_intervalo_valido(int64_t intervalo_us, uint32_t periodo_ms);

#ifdef __cplusplus
}
#endif
