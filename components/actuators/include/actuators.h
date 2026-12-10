/*
 * ============================================================================
 *  actuators.h  -  API pública dos atuadores da bicicleta
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Segundo componente da ordem de dependência (`bike_state` -> `actuators`
 *    -> `sensors` -> `tasks` -> `main`). Converte decisões lógicas (ligar o
 *    carregador, aplicar X % ao motor, acionar o alerta) em sinais elétricos
 *    nos GPIO e no periférico LEDC. Nenhuma regra de intertravamento é
 *    aplicada aqui; essas regras pertencem às tasks.
 *
 *  ATUADORES SIMBÓLICOS E EQUIVALENTE EM HARDWARE REAL
 *    - Carregador: nesta versão, um módulo de relé (KY-019). Em hardware real
 *      seria um conversor CC-CC bidirecional (frenagem regenerativa) com
 *      proteção de corrente.
 *    - Motor: nesta versão, um LED (canal verde do KY-016) comandado por PWM.
 *      Em hardware real seria um controlador (ESC) de motor BLDC; o PWM
 *      passaria a ser o sinal de acelerador, com rampa de aceleração e
 *      limite de corrente.
 *    - Alerta: buzzer ativo (KY-012), ligado ou desligado.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhuma task nem ISR própria. As funções executam no contexto da task
 *    chamadora (`app_main`, `task_freio`, `task_assistencia`).
 *
 *  DONO ÚNICO DE CADA ATUADOR (verificado por busca no código)
 *    - Carregador (relé) : somente a Task Freio (`task_freio.c: avaliar`).
 *    - Motor (PWM)       : somente a Task Assistência (`task_assistencia.c:
 *                          avaliar`, `task_assistencia`, `task_assistencia_start`).
 *    - Alerta            : somente a Task Assistência (mesmas funções).
 *    Justificativa de projeto: com um único escritor por atuador, não há
 *    disputa pelo mesmo pino nem pelo mesmo canal LEDC, e nenhuma exclusão
 *    mútua (*mutex*) por atuador é necessária. Se duas tasks escrevessem no
 *    mesmo atuador, o último comando prevaleceria de forma não determinística
 *    e seria necessário um mutex (ou a centralização do comando em uma task).
 *
 *  RECURSOS COMPARTILHADOS (definidos em actuators.c)
 *  +------------------+-----------------+---------------------------------+----------------------------------+----------------------------+
 *  | Recurso          | Tipo            | Quem escreve                    | Quem lê                          | Proteção                   |
 *  +------------------+-----------------+---------------------------------+----------------------------------+----------------------------+
 *  | `s_inicializado` | `bool` static   | `actuators_init`,               | todas as funções com hardware    | seção crítica `s_mux`      |
 *  |                  |                 | `actuators_deinit`              | (via `esta_inicializado`)        | (`portMUX`)                |
 *  | `s_motor_pct`    | `uint8_t` static| `actuators_init`,               | `actuators_motor_get_duty_pct`   | seção crítica `s_mux`      |
 *  |                  |                 | `actuators_deinit`,             |                                  | (`portMUX`)                |
 *  |                  |                 | `actuators_motor_set_duty_pct`  |                                  |                            |
 *  | GPIO do relé     | periférico      | `actuators_init`,               | `actuators_carregador_esta_      | dono único (Task Freio)    |
 *  |                  |                 | `actuators_carregador_set`      | ligado`                          |                            |
 *  | Canal LEDC motor | periférico      | `actuators_init`,               | (nenhum leitor no componente)    | dono único (Task           |
 *  |                  |                 | `actuators_motor_set_duty_pct`, |                                  | Assistência)               |
 *  |                  |                 | `actuators_deinit`              |                                  |                            |
 *  | GPIO do alerta   | periférico      | `actuators_init`,               | (nenhum leitor no componente)    | dono único (Task           |
 *  |                  |                 | `actuators_alerta_set`          |                                  | Assistência)               |
 *  +------------------+-----------------+---------------------------------+----------------------------------+----------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Funções declaradas abaixo; nenhuma fila (*queue*) é usada. Constantes
 *    internas (pinos, canal e timer do LEDC, níveis do alerta) ficam em
 *    private_include/actuators_private.h e não integram a API pública.
 *    As opções de pinagem e polaridade vêm do Kconfig.projbuild do componente.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - Nenhuma função deste módulo deve ser chamada de ISR: as funções com
 *      hardware chamam o driver LEDC/GPIO e o sistema de log, que não são
 *      seguros em contexto de interrupção. As funções puras
 *      (`actuators_rampa_proximo_passo`, `actuators_pct_para_duty`,
 *      `actuators_nivel_rele`) não têm essa restrição.
 *    - `actuators_init` deve ser chamada uma única vez, antes da criação das
 *      tasks que comandam os atuadores.
 *    - Nenhuma função bloqueia a task chamadora; a seção crítica interna
 *      (`portMUX`) dura apenas uma leitura ou atribuição.
 * ============================================================================
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * Percentual máximo aceito para o motor (100 % = potência plena).
 * Valores acima são rejeitados por `actuators_motor_set_duty_pct`
 * (ESP_ERR_INVALID_ARG) e saturados pelas funções puras.
 * ------------------------------------------------------------------------- */
#define ACTUATORS_PCT_MAX            100U

/* ---------------------------------------------------------------------------
 * Resolução do PWM do motor: 10 bits, isto é, 1024 degraus.
 * Origem: com o relógio de 80 MHz do LEDC e a frequência padrão de 5 kHz
 * (`CONFIG_BIKE_MOTOR_PWM_FREQ_HZ`), o período comporta 80 MHz / 5 kHz = 16000
 * contagens, o que limita a resolução a 13 bits. 10 bits fornecem degraus de
 * cerca de 0,1 %, resolução superior à de 1 % do comando em percentual, e
 * mantêm margem para toda a faixa de frequência do Kconfig (100 Hz a 40 kHz;
 * a 40 kHz restam 2000 contagens por período, acima de 1024).
 * ------------------------------------------------------------------------- */
#define ACTUATORS_MOTOR_PWM_BITS     10U
/* ---------------------------------------------------------------------------
 * Valor máximo do duty, em contagens do LEDC: 2^N - 1 = 1023.
 * Justificativa de projeto: utiliza-se 2^N - 1, e não 2^N, por ser o maior
 * valor aceito sem ambiguidade por todos os chips da família ESP32.
 * Consequência: 100 % corresponde a 1023/1024 do período (cerca de 99,9 %
 * de ciclo ativo), diferença imperceptível no LED.
 * ------------------------------------------------------------------------- */
#define ACTUATORS_MOTOR_DUTY_MAX     ((1U << ACTUATORS_MOTOR_PWM_BITS) - 1U)
/* ---------------------------------------------------------------------------
 * Polaridade do relé, derivada da opção `CONFIG_BIKE_RELE_ATIVO_ALTO` do
 * menuconfig: true se o relé fecha com nível lógico alto; false se fecha com
 * nível baixo (módulo ativo-baixo).
 * ------------------------------------------------------------------------- */
#ifdef CONFIG_BIKE_RELE_ATIVO_ALTO
#define ACTUATORS_RELE_ATIVO_ALTO    true
#else
#define ACTUATORS_RELE_ATIVO_ALTO    false
#endif

/* ----------------------------- ciclo de vida ----------------------------- */

/**
 * @brief Configura os GPIO e o PWM e coloca todos os atuadores no estado seguro
 *        (carregador desligado, motor a 0 %, alerta desligado).
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se já inicializado; ou o
 *         erro do driver GPIO/LEDC (por exemplo, ESP_ERR_INVALID_ARG para GPIO
 *         inválido; ESP_FAIL se a combinação frequência x resolução for inviável).
 *
 * @par Contexto de execução
 * `app_main`, antes da criação das tasks. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Escreve `s_inicializado` e `s_motor_pct` sob `s_mux` (`portMUX`).
 */
esp_err_t actuators_init(void);

/**
 * @brief Leva todos os atuadores ao estado seguro, para o canal LEDC e marca o
 *        módulo como não inicializado.
 *
 * Uso previsto: fixtures de teste. O firmware não chama esta função.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se não inicializado; ou o
 *         primeiro erro devolvido por `actuators_desligar_tudo`.
 *
 * @par Contexto de execução
 * Task de teste (Unity). Não bloqueia. Não pode ser chamada de ISR. Exige que
 * nenhuma outra task esteja comandando os atuadores.
 *
 * @par Recursos compartilhados
 * Escreve `s_inicializado` e `s_motor_pct` sob `s_mux` (`portMUX`).
 */
esp_err_t actuators_deinit(void);

/* ------------------------------- atuadores ------------------------------- */

/**
 * @brief Liga ou desliga o relé do carregador, respeitando a polaridade configurada.
 *
 * @param ligado true para fechar o relé (carregador ligado); false para abri-lo.
 * @return ESP_OK; ESP_ERR_INVALID_STATE se não inicializado; ou o erro de `gpio_set_level`.
 *
 * @par Contexto de execução
 * Task `task_freio` (dono único do relé). Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Lê `s_inicializado` sob `s_mux`; escreve o GPIO do relé.
 */
esp_err_t actuators_carregador_set(bool ligado);

/**
 * @brief Lê o estado real do pino do relé (nível elétrico, não um valor armazenado).
 *
 * @param ligado Destino do resultado, alocado pelo chamador; não pode ser NULL.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `ligado` for NULL; ESP_ERR_INVALID_STATE se não inicializado.
 *
 * @par Contexto de execução
 * Task `task_freio`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Lê `s_inicializado` sob `s_mux`; lê o GPIO do relé.
 */
esp_err_t actuators_carregador_esta_ligado(bool *ligado);

/**
 * @brief Define o duty do motor em percentual (0 a 100 %).
 *
 * @param pct Duty desejado, em %, na faixa 0..`ACTUATORS_PCT_MAX`.
 * @return ESP_OK; ESP_ERR_INVALID_STATE se não inicializado; ESP_ERR_INVALID_ARG
 *         se `pct` > 100 (o valor anterior é mantido); ou o erro do driver LEDC.
 *
 * @par Contexto de execução
 * Task `task_assistencia` (dono único do motor). Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Escreve o canal LEDC do motor; escreve `s_motor_pct` sob `s_mux` (`portMUX`).
 */
esp_err_t actuators_motor_set_duty_pct(uint8_t pct);

/**
 * @brief Devolve o último duty aplicado com sucesso, em %.
 *
 * @param pct Destino do resultado, alocado pelo chamador; não pode ser NULL.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `pct` for NULL; ESP_ERR_INVALID_STATE se não inicializado.
 *
 * @par Contexto de execução
 * Task `task_assistencia`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Lê `s_motor_pct` sob `s_mux` (`portMUX`).
 */
esp_err_t actuators_motor_get_duty_pct(uint8_t *pct);

/**
 * @brief Liga ou desliga o alerta local (buzzer).
 *
 * @param ligado true para acionar o buzzer; false para silenciá-lo.
 * @return ESP_OK; ESP_ERR_INVALID_STATE se não inicializado; ou o erro de `gpio_set_level`.
 *
 * @par Contexto de execução
 * Task `task_assistencia`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Lê `s_inicializado` sob `s_mux`; escreve o GPIO do alerta.
 */
esp_err_t actuators_alerta_set(bool ligado);

/**
 * @brief Leva todos os atuadores ao estado seguro, na ordem motor, carregador, alerta.
 *
 * Todos os atuadores são comandados mesmo que um deles falhe.
 *
 * @return ESP_OK se os três comandos tiveram sucesso; caso contrário, o
 *         primeiro erro encontrado, na ordem motor, carregador, alerta.
 *
 * @par Contexto de execução
 * Task chamadora de `actuators_deinit`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Os mesmos de `actuators_motor_set_duty_pct`, `actuators_carregador_set` e `actuators_alerta_set`.
 */
esp_err_t actuators_desligar_tudo(void);

/* -------------------- lógica pura (testável sem hardware) ------------------ */

/**
 * @brief Calcula o próximo duty (em %) de uma rampa por software, limitado a
 *        `passo_pct` por chamada.
 *
 * Função pura: sem hardware e sem estado.
 *
 * @param atual_pct Duty atual, em %; valores acima de 100 são saturados em 100.
 * @param alvo_pct Duty de destino, em %; valores acima de 100 são saturados em 100.
 * @param passo_pct Variação máxima por chamada, em %; 0 desativa a rampa (devolve o alvo).
 * @return Próximo duty, em %, na faixa 0..100, sem ultrapassar o alvo.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR (não acessa estado nem hardware).
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
uint8_t actuators_rampa_proximo_passo(uint8_t atual_pct, uint8_t alvo_pct, uint8_t passo_pct);

/**
 * @brief Converte percentual em contagem de duty do LEDC, com arredondamento ao
 *        inteiro mais próximo; satura em `ACTUATORS_PCT_MAX`.
 *
 * Função pura: sem GPIO e sem estado.
 *
 * @param pct Duty em %; valores acima de 100 são tratados como 100.
 * @return Contagem de duty na faixa 0..`ACTUATORS_MOTOR_DUTY_MAX` (1023).
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
uint32_t actuators_pct_para_duty(uint8_t pct);

/**
 * @brief Devolve o nível lógico do pino do relé para o estado desejado, dada a polaridade.
 *
 * Função pura.
 *
 * @param ligado Estado desejado do relé (true = fechado).
 * @param ativo_alto true se o relé fecha com nível alto; false se fecha com nível baixo.
 * @return 1 (nível alto) ou 0 (nível baixo).
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR.
 *
 * @par Recursos compartilhados
 * Nenhum.
 */
uint32_t actuators_nivel_rele(bool ligado, bool ativo_alto);

#ifdef __cplusplus
}
#endif
