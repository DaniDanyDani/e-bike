/*
 * ============================================================================
 *  bike_state.h  -  API pública do estado compartilhado da bicicleta
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Primeiro componente da ordem de dependência (`bike_state` -> `actuators`
 *    -> `sensors` -> `tasks` -> `main`). Mantém a única cópia do estado lógico
 *    da bicicleta (`estado_bicicleta_t`) e oferece acesso serializado a ela:
 *    um conjunto de funções de escrita (*setters*), cada uma responsável por um
 *    grupo de campos, e uma função de leitura por cópia integral
 *    (`bike_state_snapshot`). O componente apenas armazena dados; nenhuma regra
 *    de intertravamento é aplicada aqui (essas regras pertencem às tasks).
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhuma task nem ISR própria. As funções executam no contexto da task
 *    chamadora (`app_main`, `task_roda`, `task_freio`, `task_inclinacao`,
 *    `task_assistencia`, `task_telemetria`).
 *
 *  RECURSOS COMPARTILHADOS (definidos em bike_state.c)
 *  +-----------------+---------------------+------------------------------+---------------------------+-------------------------------+
 *  | Recurso         | Tipo                | Quem escreve                 | Quem lê                   | Proteção                      |
 *  +-----------------+---------------------+------------------------------+---------------------------+-------------------------------+
 *  | `s_estado`      | `estado_bicicleta_t`| setters (tasks Roda, Freio,  | `bike_state_snapshot`     | exclusão mútua (`s_mutex`)    |
 *  |                 | (`static`)          | Inclinação, Assistência)     | (tasks Freio, Assistência,|                               |
 *  |                 |                     |                              | Telemetria)               |                               |
 *  | `s_mutex`       | `SemaphoreHandle_t` | `bike_state_init`,           | todas as funções da API   | ordem de inicialização: criado|
 *  |                 | (mutex estático)    | `bike_state_deinit`          | (por meio de `lock`)      | antes das tasks (`app_main`)  |
 *  +-----------------+---------------------+------------------------------+---------------------------+-------------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Funções declaradas abaixo; nenhuma fila (*queue*) é usada. O ponto de
 *    teste `bike_state_test_get_mutex` fica em private_include/
 *    (bike_state_private.h) e não integra a API pública.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - Nenhuma função deste módulo pode ser chamada de ISR: todas (exceto
 *      `bike_state_deinit`) tomam uma exclusão mútua (*mutex*) com espera
 *      bloqueante, operação proibida em contexto de interrupção.
 *    - `bike_state_init` deve ser chamada uma única vez, antes da criação das
 *      tasks que usam a API.
 *    - Toda chamada pode bloquear a task chamadora por até
 *      `BIKE_STATE_TIMEOUT_MS` (20 ms).
 * ============================================================================
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"


#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * Tempo máximo de espera pela exclusão mútua (*mutex*) do estado, em ms.
 *
 * Justificativa de projeto: `portMAX_DELAY` (espera indefinida) não é usado
 * porque um impasse (*deadlock*) ou uma task travada segurando o mutex
 * paralisaria silenciosamente todas as tasks que acessam o estado. Com um
 * limite finito, a chamada retorna `ESP_ERR_TIMEOUT` e a falha torna-se
 * observável no log. O valor de 20 ms é muito superior ao tempo em que o
 * mutex é efetivamente mantido (cópia de uma estrutura pequena) e inferior ao
 * menor período padrão de task (50 ms, ciclo da Assistência).
 * Com o FreeRTOS a 100 Hz, corresponde a 2 *ticks*.
 * ------------------------------------------------------------------------- */
#define BIKE_STATE_TIMEOUT_MS   20U
/* Limites de plausibilidade aceitos por `bike_state_set_temperatura`, em °C.
 * Origem dos valores: -273.15 °C é o zero absoluto (nenhuma leitura física
 * pode ser inferior). 150 °C excede a faixa útil do NTC dos módulos
 * KY-013/KY-028 e coincide com o limite superior de medição do LM35; leituras
 * acima desse valor são tratadas como defeito do sensor ou do ADC. */
#define TEMPERATURA_MIN_C   (-273.15f)
#define TEMPERATURA_MAX_C   (150.0f)

/* ---------------------------------------------------------------------------
 * Estado lógico completo da bicicleta.
 *
 * Existe uma única instância (`s_estado`, em bike_state.c), acessível apenas
 * por meio das funções deste cabeçalho. Quem lê recebe uma cópia integral
 * obtida sob exclusão mútua; portanto, campos gravados juntos (por exemplo,
 * `freio_acionado` e `carregador_ligado`) nunca são observados em estados
 * intermediários.
 * ------------------------------------------------------------------------- */
typedef struct {
    float    velocidade_kmh;        /* Velocidade calculada pela Task Roda      */
    uint32_t pulsos_total;          /* Pulsos do Hall acumulados (odômetro)     */
    uint32_t contador_frenagens;    /* Conta a quantidade de frenagens          */
    bool     freio_acionado;        /* true = manete apertada                   */
    bool     carregador_ligado;     /* true = relé KY-019 do carregador fechado */
    bool     assistencia_solicitada;/* true = botão do guidão pressionado       */
    bool     assistencia_ativa;     /* true = motor efetivamente ligado         */
    bool     inclinada;             /* true = KY-020 indica inclinação perigosa */
    float    temperatura_c;         /* Temperatura em °C (NTC ou LM35)          */
    uint8_t  motor_duty_pct;        /* Duty do PWM do motor simulado, 0..100    */
    uint32_t atualizado_em_ms;      /* Instante da última escrita (ms desde boot)*/
} estado_bicicleta_t;

/*
 * Observação comum a todas as funções abaixo:
 *   - Contexto de execução: qualquer task; nunca ISR.
 *   - Recurso compartilhado: `s_mutex` (bike_state.c), tomado com timeout de
 *     `BIKE_STATE_TIMEOUT_MS`; protege `s_estado`.
 *   - A documentação completa (chamadores, efeitos colaterais) está junto à
 *     definição de cada função, em bike_state.c.
 */

/**
 * @brief Cria a exclusão mútua (*mutex*) do módulo e zera o estado.
 *
 * Deve ser chamada uma única vez, antes da criação das tasks e da habilitação
 * das interrupções.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se o módulo já estava
 *         inicializado; ESP_FAIL se a criação do mutex falhar.
 *
 * @par Contexto de execução
 * `app_main`, na partida, antes de qualquer outra task usar a API. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Escreve `s_mutex` e `s_estado` sem proteção (ainda não há concorrência).
 */
esp_err_t bike_state_init(void);

/**
 * @brief Destrói a exclusão mútua (*mutex*) e devolve o módulo ao estado "não inicializado".
 *
 * Existe para permitir testes isolados (cada teste começa do zero). Em
 * produção o estado permanece válido até o desligamento e esta função não é
 * chamada. Não deve ser chamada enquanto outras tasks ainda usam a API: elas
 * passariam a receber ESP_ERR_INVALID_STATE.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se o módulo não estava inicializado.
 *
 * @par Contexto de execução
 * Fixtures de teste (`setUp`/`tearDown`). Não bloqueia.
 *
 * @par Recursos compartilhados
 * Destrói e anula `s_mutex` sem tomá-lo; exige ausência de outros usuários.
 */
esp_err_t bike_state_deinit(void);

/**
 * @brief Copia o estado atual para `*saida` (padrão "snapshot").
 *
 * @param saida Destino da cópia, alocado pelo chamador (normalmente na pilha); não pode ser NULL.
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_ARG se `saida` for NULL;
 *         ESP_ERR_INVALID_STATE se `bike_state_init` não foi chamada;
 *         ESP_ERR_TIMEOUT se o mutex permanecer ocupado por mais de `BIKE_STATE_TIMEOUT_MS`.
 *
 * @par Contexto de execução
 * Qualquer task; bloqueia por até `BIKE_STATE_TIMEOUT_MS`. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_mutex` (leitura de `s_estado`).
 */
esp_err_t bike_state_snapshot(estado_bicicleta_t *saida);

/*
 * Funções de escrita (setters): cada uma grava um grupo de campos e o carimbo
 * `atualizado_em_ms`, sob o mutex. Códigos de retorno comuns: ESP_OK;
 * ESP_ERR_INVALID_STATE (`bike_state_init` não chamada); ESP_ERR_TIMEOUT
 * (mutex ocupado por mais de `BIKE_STATE_TIMEOUT_MS`).
 * `bike_state_set_temperatura` retorna também ESP_ERR_INVALID_ARG para valor
 * não finito ou fora de [`TEMPERATURA_MIN_C`, `TEMPERATURA_MAX_C`].
 * Contexto: qualquer task, nunca ISR. Escritor previsto de cada grupo:
 *   - `bike_state_set_velocidade`              : Task Roda.
 *   - `bike_state_set_freio`                   : Task Freio.
 *   - `bike_state_set_assistencia_solicitada`  : Task Assistência.
 *   - `bike_state_set_assistencia`             : Task Assistência (duty saturado em 100 %).
 *   - `bike_state_set_inclinada`               : Task Inclinação.
 *   - `bike_state_set_temperatura`             : Task Assistência.
 *   - `bike_state_incrementar_frenagens`       : Task Freio (incremento atômico do contador).
 */
esp_err_t bike_state_set_velocidade(float velocidade_kmh, uint32_t pulsos_total);
esp_err_t bike_state_set_freio(bool freio_acionado, bool carregador_ligado);
esp_err_t bike_state_set_assistencia_solicitada(bool solicitada);
esp_err_t bike_state_set_assistencia(bool ativa, uint8_t motor_duty_pct);
esp_err_t bike_state_set_inclinada(bool inclinada);
esp_err_t bike_state_set_temperatura(float temperatura_c);
esp_err_t bike_state_incrementar_frenagens(void);

#ifdef __cplusplus
}
#endif