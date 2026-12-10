/*
 * ============================================================================
 *  task_assistencia.h  -  API da Task Assistência (prioridade 3) e regras de
 *                         intertravamento
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Dona única do motor (e do alerta). A cada ciclo aplica as regras de
 *    intertravamento ao estado da bicicleta e comanda o PWM do motor
 *    simulado e o alerta. Nenhum outro módulo do firmware comanda o motor:
 *    a Task Freio comanda apenas o relé do carregador.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Task `task_assistencia` (prioridade `PRIO_ASSISTENCIA` = 3, pilha
 *    `STACK_ASSISTENCIA_BYTES` = 4096 bytes, ciclo de `ASSIST_PERIODO_MS` =
 *    50 ms), criada por `task_assistencia_start`. As funções puras
 *    (`assistencia_*`) executam em qualquer contexto.
 *
 *  RECURSOS COMPARTILHADOS (detalhes em task_assistencia.c)
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *  | Recurso                 | Tipo               | Quem escreve                  | Quem lê                        | Proteção                  |
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *  | `fila_eventos`          | fila (*queue*) de  | Task Freio, Task Inclinação   | Task Assistência (desperta)    | primitiva do FreeRTOS     |
 *  |                         | `evento_t`         |                               |                                |                           |
 *  | `fila_botao`            | fila de            | ISR do botão (sensors_irq)    | Task Assistência (esvazia)     | primitiva do FreeRTOS     |
 *  |                         | `sensors_evt_t`    |                               |                                |                           |
 *  | bike_state              | estado da          | Task Assistência (botão,      | Task Assistência (freio,       | exclusão mútua (*mutex*)  |
 *  |                         | bicicleta          | motor, temperatura)           | inclinação, carregador, veloc.)| do bike_state             |
 *  | estatísticas e controle | `static`           | Task Assistência e chamador   | Task Assistência e chamador    | seção crítica `portMUX`   |
 *  | semáforo de parada      | semáforo binário   | Task Assistência (`give`)     | `task_assistencia_stop`        | primitiva do FreeRTOS     |
 *  | motor (PWM) e alerta    | atuadores          | Task Assistência (dona única) | Task Assistência               | dono único                |
 *  +-------------------------+--------------------+-------------------------------+--------------------------------+---------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Entradas : `fila_eventos` (`evento_t` da Task Freio e da Task
 *               Inclinação, usados somente para despertar a task),
 *               `fila_botao` (`sensors_evt_t`, apenas esvaziada), bike_state
 *               (níveis) e leitor de temperatura (injetável).
 *    Saídas   : actuators (motor, alerta) e bike_state.
 *    Chamadores da API (obtidos por busca): main.c (`app_main`,
 *    `imprimir_diagnostico`) e os testes do componente.
 *
 *  TABELA DE REGRAS (`assistencia_decidir`, prioridade decrescente)
 *     1 estado indisponível -> corta
 *     2 freio acionado      -> corta
 *     3 inclinação perigosa -> corta (+ alerta se o botão estiver pressionado)
 *     4 carregador ligado   -> corta
 *     5 temperatura alta    -> corta + alerta (com histerese)
 *     6 temperatura inválida-> corta + alerta
 *     7 rearme pendente     -> corta (até o botão ser solto)
 *     8 velocidade alta     -> rampa até 0 (com histerese)
 *     9 botão pressionado   -> rampa até o duty alvo
 *    10 botão solto         -> rampa até 0
 *    "Corta" significa duty 0 imediatamente, sem rampa. As regras 5 e 6 só
 *    atuam com `BIKE_TEMP_PROTECAO` habilitada. Toda condição das regras 1
 *    a 6 exige, depois de desaparecer, soltar e pressionar o botão
 *    novamente (rearme).
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    As funções da API não podem ser chamadas de ISR.
 *    `task_assistencia_start` e `task_assistencia_stop` não devem executar
 *    de forma concorrente entre si.
 * ============================================================================
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * Valor booleano de `CONFIG_BIKE_TEMP_PROTECAO` (Kconfig), utilizável em
 * expressões C. Usado por `assistencia_params_padrao` e pelo log
 * "e-bike: pronta" de main.c.
 * ------------------------------------------------------------------------- */
#ifdef CONFIG_BIKE_TEMP_PROTECAO
#define ASSIST_PROTECAO_TERMICA   true
#else
#define ASSIST_PROTECAO_TERMICA   false
#endif

/* ----------------------------- lógica pura ---------------------------------- */

/* ---------------------------------------------------------------------------
 * Parâmetros das regras, normalmente obtidos do Kconfig por
 * `assistencia_params_padrao`. Percentuais em %, velocidades em km/h,
 * temperaturas em graus Celsius.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint8_t duty_alvo_pct;
    uint8_t passo_subida_pct;
    uint8_t passo_descida_pct;
    float   vel_limite_kmh;
    float   vel_histerese_kmh;
    bool    protecao_termica;
    float   temp_limite_c;
    float   temp_retomada_c;
} assist_params_t;

/* ---------------------------------------------------------------------------
 * Entradas de uma decisão, montadas pela task a cada avaliação.
 * ------------------------------------------------------------------------- */
typedef struct {
    bool  estado_valido;     /* o snapshot do bike_state foi obtido?         */
    bool  botao;             /* botão do guidão (já filtrado)                */
    bool  freio;
    bool  inclinada;
    bool  carregador;
    float velocidade_kmh;
    bool  temp_valida;       /* há leitura de temperatura confiável?         */
    float temp_c;
} assist_entrada_t;

/** Memória entre ciclos (pertence à task chamadora; sem globais). */
typedef struct {
    bool rearme_pendente;    /* exige soltar o botão antes de assistir       */
    bool termico_bloqueado;  /* histerese da temperatura                     */
    bool vel_bloqueada;      /* histerese da velocidade                      */
} assist_memoria_t;

/* Modo de aplicação do alvo de duty. */
typedef enum {
    ASSIST_MODO_CORTE = 0,   /* motor a 0 imediatamente, sem rampa           */
    ASSIST_MODO_RAMPA,       /* aproxima o duty do alvo pela rampa           */
} assist_modo_t;

/* Motivo da decisão; um por regra (texto em `assistencia_motivo_str`). */
typedef enum {
    ASSIST_MOTIVO_NENHUM = 0,            /* só estado inicial; nunca é devolvido */
    ASSIST_MOTIVO_ESTADO_INDISPONIVEL,
    ASSIST_MOTIVO_FREIO,
    ASSIST_MOTIVO_INCLINACAO,
    ASSIST_MOTIVO_CARREGADOR,
    ASSIST_MOTIVO_TEMPERATURA,
    ASSIST_MOTIVO_TEMP_INVALIDA,
    ASSIST_MOTIVO_REARME,
    ASSIST_MOTIVO_VELOCIDADE,
    ASSIST_MOTIVO_ASSISTINDO,
    ASSIST_MOTIVO_BOTAO_SOLTO,
    ASSIST_MOTIVO_TOTAL,                 /* sentinela: número de motivos       */
} assist_motivo_t;

/* Resultado de uma decisão. */
typedef struct {
    uint8_t         duty_alvo_pct;
    assist_modo_t   modo;
    bool            alerta;
    assist_motivo_t motivo;
} assist_saida_t;

/**
 * @brief Monta os parâmetros das regras a partir do Kconfig.
 *
 * @return Parâmetros (por valor).
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
assist_params_t assistencia_params_padrao(void);

/**
 * @brief Inicializa a memória de partida: rearme pendente, sem bloqueios.
 *
 * O botão precisa ser solto após a partida antes de a assistência atuar.
 *
 * @param m Memória (pertence ao chamador); NULL é ignorado.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (apenas `*m`).
 */
void            assistencia_memoria_init(assist_memoria_t *m);

/**
 * @brief Aplica a tabela de regras e atualiza a memória (histereses e rearme).
 *
 * @param e Entradas (somente leitura).
 * @param m Memória entre ciclos (pertence ao chamador; atualizada).
 * @param p Parâmetros (somente leitura).
 * @return Decisão. Qualquer ponteiro NULL resulta em corte (falha para o
 *         lado seguro).
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante se cada chamador usar sua
 * própria memória.
 *
 * @par Recursos compartilhados
 * Nenhum (apenas `*m`).
 */
assist_saida_t  assistencia_decidir(const assist_entrada_t *e, assist_memoria_t *m, const assist_params_t *p);

/**
 * @brief Devolve o texto ASCII de um motivo, para log.
 *
 * @param motivo Motivo.
 * @return Texto constante (não liberar); "nenhum" para valores fora da
 *         tabela.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
const char     *assistencia_motivo_str(assist_motivo_t motivo);

/* -------------------------------- a task ----------------------------------- */

/* ---------------------------------------------------------------------------
 * Configuração da task. Copiada por `task_assistencia_start`; as filas
 * pertencem ao chamador e devem existir enquanto a task executar.
 *   `periodo_ms`        : 0 seleciona `ASSIST_PERIODO_MS`; caso contrário,
 *                         >= `ASSIST_PERIODO_MIN_MS` e múltiplo do tique.
 *   `leitor_temperatura`: NULL seleciona `sensors_temperatura_ler`; os
 *                         testes injetam um leitor simulado (injeção de
 *                         dependência).
 *   `temp_periodo_ms`   : 0 seleciona `ASSIST_TEMP_PERIODO_MS`; caso
 *                         contrário, >= `periodo_ms` e múltiplo dele.
 * ------------------------------------------------------------------------- */
typedef struct {
    QueueHandle_t fila_eventos;   /* itens de EVENTO_ITEM_SIZE                */
    QueueHandle_t fila_botao;     /* itens de SENSORS_EVT_ITEM_SIZE           */
    uint32_t      periodo_ms;     /* 0 = ASSIST_PERIODO_MS; múltiplo do tick  */
    /* Leitor de temperatura. NULL = sensors_temperatura_ler (o real). Os
     * testes injetam um leitor simulado (injeção de dependência). */
    esp_err_t   (*leitor_temperatura)(float *celsius);
    uint32_t      temp_periodo_ms; /* 0 = ASSIST_TEMP_PERIODO_MS; múltiplo de periodo_ms */
} task_assistencia_cfg_t;

/* ---------------------------------------------------------------------------
 * Estatísticas da task, zeradas em `task_assistencia_start`. Escritas pela
 * task sob a seção crítica `s_mux` (task_assistencia.c); lidas por
 * `task_assistencia_stats_obter`.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint32_t ciclos;              /* ciclos periódicos                         */
    uint32_t ciclos_atrasados;    /* ciclo começou depois do instante previsto */
    uint32_t eventos_recebidos;   /* eventos de Freio/Inclinação consumidos    */
    uint32_t eventos_botao;       /* eventos da ISR do botão esvaziados        */
    uint32_t falhas;              /* erros de estado, atuador e leitura do botão */
} task_assistencia_stats_t;

/**
 * @brief Leva motor e alerta ao estado seguro e cria a Task Assistência.
 *
 * @param cfg Configuração (pertence ao chamador; copiada).
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `cfg` ou alguma fila for NULL ou
 *         se os períodos forem inválidos; ESP_ERR_INVALID_STATE se a task
 *         já estiver em execução; o erro de `actuators_motor_set_duty_pct`
 *         (por exemplo, actuators não inicializado), caso em que a task não
 *         é criada.
 *
 * @par Contexto de execução
 * Qualquer task (em produção, `app_main`). Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_mux` (`portMUX`); motor e alerta (actuators).
 */
esp_err_t task_assistencia_start(const task_assistencia_cfg_t *cfg);

/**
 * @brief Solicita o término; a task deixa motor e alerta desligados ao sair.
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
esp_err_t task_assistencia_stop(void);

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
esp_err_t task_assistencia_stats_obter(task_assistencia_stats_t *stats);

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
uint32_t  task_assistencia_stack_livre_bytes(void);

#ifdef __cplusplus
}
#endif
