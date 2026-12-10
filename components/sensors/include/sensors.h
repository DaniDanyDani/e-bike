/*
 * ============================================================================
 *  sensors.h  -  API pública dos sensores lidos por consulta periódica
 *                (inclinação KY-020 e temperatura por ADC)
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Terceiro componente da ordem de dependência (`bike_state` ->
 *    `actuators` -> `sensors` -> `tasks` -> `main`). Converte sinais
 *    elétricos em grandezas do projeto: "bicicleta inclinada?" e
 *    "temperatura em °C". Os sensores lidos por interrupção (freio, botão
 *    de assistência e Hall) são tratados em sensors_irq.h.
 *    O componente contém duas camadas:
 *      - lógica pura (divisor de tensão, modelo Beta, LM35, polaridade,
 *        filtro anti-ressalto, janela de tensão válida): sem hardware,
 *        testável sem a placa;
 *      - driver fino (GPIO, ADC *oneshot* e calibração): sem regra de
 *        decisão.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhuma task nem ISR própria (biblioteca passiva). As funções executam
 *    no contexto da task chamadora. Chamadores em produção (obtidos por
 *    busca):
 *      - main.c             : `sensors_init` (em `app_main`).
 *      - task_inclinacao.c  : `sensors_inclinacao_ler_bruto`,
 *                             `sensors_debounce_init`,
 *                             `sensors_debounce_passo` (Task Inclinação,
 *                             período de 200 ms).
 *      - task_assistencia.c : `sensors_temperatura_ler` (Task Assistência,
 *                             a cada 1000 ms), `sensors_debounce_init` e
 *                             `sensors_debounce_passo` (filtro do botão).
 *    Regra de projeto: um único leitor por sensor (inclinação: Task
 *    Inclinação; temperatura: Task Assistência). O handle de calibração do
 *    ADC não é seguro para uso simultâneo por várias tasks (documentação do
 *    ESP-IDF), e o filtro anti-ressalto guarda estado na estrutura do
 *    chamador.
 *
 *  RECURSOS COMPARTILHADOS (definidos em sensors.c)
 *  +------------------+--------------------------+------------------------+------------------------------+-------------------------+
 *  | Recurso          | Tipo                     | Quem escreve           | Quem lê                      | Proteção                |
 *  +------------------+--------------------------+------------------------+------------------------------+-------------------------+
 *  | `s_inicializado` | `bool` static            | `sensors_init`,        | todas as funções com         | seção crítica `s_mux`   |
 *  |                  |                          | `sensors_deinit`       | hardware                     | (`portMUX`)             |
 *  | `s_adc`,         | handles do ADC e canal   | `sensors_init`,        | `sensors_ntc_ler_mv`         | escritos só com o módulo|
 *  | `s_cali`,        | (static)                 | `sensors_deinit`       |                              | não inicializado; um    |
 *  | `s_canal`        |                          |                        |                              | único leitor (contrato) |
 *  | ADC1             | periférico               | `sensors_init` (reserva| `sensors_ntc_ler_mv`         | mutex interno do driver |
 *  |                  |                          | a unidade)             |                              | (`adc_oneshot_read`)    |
 *  | GPIO inclinação  | periférico               | `sensors_init`         | `sensors_inclinacao_ler_     | leitor único: Task      |
 *  |                  |                          |                        | bruto`                       | Inclinação              |
 *  +------------------+--------------------------+------------------------+------------------------------+-------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Funções declaradas abaixo; nenhuma fila (*queue*) nem exclusão mútua
 *    (*mutex*) própria. Constantes internas (pinos, janela de tensão válida,
 *    Vref padrão) ficam em private_include/sensors_private.h. As opções de
 *    pinagem, polaridade e calibração vêm do Kconfig.projbuild do componente
 *    (menu "E-Bike: Sensores").
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - Nenhuma função com hardware pode ser chamada de ISR: `adc_oneshot_read`
 *      usa *mutex* interno, e o log não é seguro nesse contexto. As funções
 *      puras não têm essa restrição.
 *    - `sensors_init` e `sensors_deinit` não podem executar de forma
 *      concorrente com as leituras.
 *
 *  ELEMENTOS SIMBÓLICOS E EQUIVALENTE EM HARDWARE REAL
 *    - KY-020: chave de esfera, que informa apenas "inclinou". Em uma
 *      bicicleta real seria usado um acelerômetro ou IMU (por exemplo,
 *      MPU6050 por I2C), que informa o ângulo.
 *    - NTC: em hardware real o sensor ficaria no motor ou na bateria, com
 *      cabo blindado e filtro, e o resistor fixo seria de precisão (1 %).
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
 * Polaridades derivadas do menuconfig.
 *   `SENSORS_NTC_NO_LADO_ALTO`      : `CONFIG_BIKE_NTC_NO_LADO_ALTO`; true se
 *                                     o NTC está entre VCC e a saída do
 *                                     divisor.
 *   `SENSORS_INCLINACAO_ATIVO_ALTO` : `CONFIG_BIKE_INCLINACAO_ATIVO_ALTO`;
 *                                     true se nível alto significa
 *                                     inclinado.
 * ------------------------------------------------------------------------- */
#ifdef CONFIG_BIKE_NTC_NO_LADO_ALTO
#define SENSORS_NTC_NO_LADO_ALTO         true
#else
#define SENSORS_NTC_NO_LADO_ALTO         false
#endif

#ifdef CONFIG_BIKE_INCLINACAO_ATIVO_ALTO
#define SENSORS_INCLINACAO_ATIVO_ALTO    true
#else
#define SENSORS_INCLINACAO_ATIVO_ALTO    false
#endif

/* ---------------------------------------------------------------------------
 * Faixa de temperatura considerada plausível, em °C. Uma temperatura
 * calculada fora dela é tratada como falha de sensor
 * (`sensors_temperatura_ler` devolve ESP_ERR_INVALID_RESPONSE).
 * Origem: -40 °C e 125 °C são os limites usuais de operação de um NTC de
 * 10 kΩ encapsulado em epóxi.
 * ------------------------------------------------------------------------- */
#define SENSORS_TEMP_MIN_C   (-40.0f)
#define SENSORS_TEMP_MAX_C   (125.0f)

/* ---------------------------------------------------------------------------
 * Sensibilidade do LM35: saída linear de 10 mV por grau Celsius (datasheet).
 * ------------------------------------------------------------------------- */
#define SENSORS_LM35_MV_POR_GRAU   10.0f

/**
 * @brief Converte a tensão de saída do LM35 (mV) em temperatura (°C), somando o offset de calibração.
 *
 * @param mv Tensão de saída do LM35, em mV (>= 0).
 * @param offset_c Correção de calibração, em °C.
 * @return Temperatura em °C (mV / 10 + offset); NaN se `mv` for NaN, infinito ou negativo.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 */
float sensors_lm35_mv_para_celsius(float mv, float offset_c);

/* --------------------------- lógica pura ---------------------------------- */

/* ---------------------------------------------------------------------------
 * Parâmetros do divisor de tensão e do NTC. Em produção são preenchidos a
 * partir do menuconfig por `sensors_ntc_params_padrao`; os testes `[logica]`
 * usam valores próprios, independentes do menuconfig.
 * ------------------------------------------------------------------------- */
typedef struct {
    float vcc_mv;            /* tensão de alimentação do divisor (mV)       */
    float r_fixo_ohms;       /* resistor fixo do divisor (Ω)                */
    float r0_ohms;           /* resistência do NTC em t0_c (Ω)              */
    float t0_c;              /* temperatura de referência do NTC (°C)       */
    float beta;              /* constante Beta (K)                          */
    bool  ntc_no_lado_alto;  /* true: VCC -> NTC -> saída -> R fixo -> GND  */
    float offset_c;          /* correção de calibração (°C)                 */
} sensors_ntc_params_t;

/**
 * @brief Devolve os parâmetros do NTC preenchidos a partir do menuconfig.
 *
 * @return Estrutura com `CONFIG_BIKE_NTC_*`; o offset é convertido de décimos de grau para °C.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (somente constantes de compilação).
 */
sensors_ntc_params_t sensors_ntc_params_padrao(void);

/**
 * @brief Calcula a resistência do NTC (Ω) a partir da tensão de saída do divisor (mV).
 *
 * @param mv Tensão na saída do divisor, em mV; válida no intervalo aberto (0, `vcc_mv`).
 * @param p Parâmetros do divisor (pertence ao chamador; somente leitura).
 * @return Resistência em Ω; NaN se `mv` <= 0, `mv` >= `vcc_mv`, `mv` for NaN ou `p` for NULL
 *         (divisor em curto ou aberto).
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 */
float sensors_ntc_resistencia_ohms(float mv, const sensors_ntc_params_t *p);

/**
 * @brief Converte a resistência do NTC em temperatura (°C) pelo modelo Beta, sem aplicar o offset.
 *
 * @param r_ntc_ohms Resistência do NTC, em Ω (> 0).
 * @param p Parâmetros do NTC (pertence ao chamador; somente leitura).
 * @return Temperatura em °C; NaN se a entrada for inválida.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 */
float sensors_ntc_resistencia_para_celsius(float r_ntc_ohms, const sensors_ntc_params_t *p);

/**
 * @brief Converte a tensão do divisor (mV) em temperatura (°C): resistência, modelo Beta e offset.
 *
 * @param mv Tensão na saída do divisor, em mV.
 * @param p Parâmetros do NTC (pertence ao chamador; somente leitura).
 * @return Temperatura em °C; NaN se a entrada for inválida.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 */
float sensors_ntc_mv_para_celsius(float mv, const sensors_ntc_params_t *p);

/**
 * @brief Converte o nível do pino (0 ou 1) em "ativo?", dada a polaridade.
 *
 * @param nivel Nível lido do pino (0 = baixo; qualquer outro valor = alto).
 * @param ativo_alto true se o nível alto significa "ativo".
 * @return true se o sinal está ativo.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR (é chamada pela ISR do freio e do botão). Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 */
bool sensors_nivel_para_ativo(int nivel, bool ativo_alto);

/* ---------------------------------------------------------------------------
 * Estado do filtro anti-ressalto por contagem. A estrutura pertence à task
 * chamadora (variável local da task), o que dispensa variáveis globais e
 * proteção: cada task mantém o seu próprio filtro.
 * ------------------------------------------------------------------------- */
typedef struct {
    bool    estavel;     /* último valor confirmado                        */
    bool    candidato;   /* valor divergente em observação                 */
    uint8_t contagem;    /* leituras consecutivas do candidato             */
} sensors_debounce_t;

/**
 * @brief Inicializa o filtro anti-ressalto com o valor estável indicado e contagem zero.
 *
 * @param d Filtro (pertence ao chamador); NULL é ignorado.
 * @param inicial Valor estável inicial.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum: escreve apenas na estrutura do chamador.
 */
void sensors_debounce_init(sensors_debounce_t *d, bool inicial);

/**
 * @brief Alimenta o filtro com uma leitura bruta e devolve o valor estável.
 *
 * A mudança só é aceita após `necessarias` leituras iguais e consecutivas;
 * 0 ou 1 equivalem a nenhum filtro.
 *
 * @param d Filtro (pertence ao chamador).
 * @param leitura_bruta Leitura atual, sem filtro.
 * @param necessarias Leituras consecutivas exigidas para confirmar a mudança.
 * @return Valor estável após a leitura; false se `d` for NULL.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum: lê e escreve apenas a estrutura do chamador.
 */
bool sensors_debounce_passo(sensors_debounce_t *d, bool leitura_bruta, uint8_t necessarias);

/* ------------------------------- driver ----------------------------------- */

/**
 * @brief Configura o GPIO da inclinação, o ADC1 e a calibração do ADC.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se já inicializado; ESP_ERR_NOT_FOUND se o
 *         pino não for de ADC ou se o ADC1 já estiver reservado; ESP_ERR_INVALID_ARG se o pino
 *         pertencer ao ADC2; ou outro erro do driver GPIO/ADC.
 *
 * @par Contexto de execução
 * `app_main`, antes da criação das tasks. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Escreve `s_adc`, `s_cali`, `s_canal` e, sob `s_mux` (`portMUX`), `s_inicializado`.
 */
esp_err_t sensors_init(void);

/**
 * @brief Libera o ADC1, a calibração e o pino da inclinação (operação simétrica a `sensors_init`).
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se não inicializado; ou o erro do driver ADC.
 *
 * @par Contexto de execução
 * Task chamadora (testes). Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Escreve `s_inicializado` sob `s_mux` (`portMUX`), depois `s_adc` e `s_cali`.
 */
esp_err_t sensors_deinit(void);

/**
 * @brief Lê o sensor de inclinação sem filtro anti-ressalto.
 *
 * @param inclinado Destino do resultado (pertence ao chamador): true se inclinado.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `inclinado` for NULL; ESP_ERR_INVALID_STATE sem init.
 *
 * @par Contexto de execução
 * Task Inclinação (leitor único). Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Lê `s_inicializado` sob `s_mux` (`portMUX`) e o GPIO da inclinação.
 */
esp_err_t sensors_inclinacao_ler_bruto(bool *inclinado);

/**
 * @brief Lê a tensão na entrada analógica, em mV calibrados (média de `CONFIG_BIKE_NTC_AMOSTRAS` conversões).
 *
 * Útil também para calibração em bancada.
 *
 * @param mv Destino do resultado, em mV (pertence ao chamador).
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `mv` for NULL; ESP_ERR_INVALID_STATE sem init;
 *         ESP_ERR_TIMEOUT ou outro erro do driver ADC.
 *
 * @par Contexto de execução
 * Task Assistência (via `sensors_temperatura_ler`) ou testes. Bloqueia apenas pelo tempo das
 * conversões. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Lê `s_inicializado` sob `s_mux`; usa `s_adc`, `s_canal` e `s_cali` (leitor único).
 */
esp_err_t sensors_ntc_ler_mv(float *mv);

/**
 * @brief Lê a temperatura em °C pelo sensor selecionado no menuconfig (NTC ou LM35).
 *
 * @param celsius Destino do resultado, em °C (pertence ao chamador); só é escrito em sucesso.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `celsius` for NULL; ESP_ERR_INVALID_RESPONSE se a tensão
 *         estiver fora da janela válida (sensor desconectado, em curto ou ADC saturado) ou se o
 *         resultado sair de `SENSORS_TEMP_MIN_C`..`SENSORS_TEMP_MAX_C`; ou o erro de
 *         `sensors_ntc_ler_mv`.
 *
 * @par Contexto de execução
 * Task Assistência (leitor único, a cada 1000 ms). Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Os mesmos de `sensors_ntc_ler_mv`.
 */
esp_err_t sensors_temperatura_ler(float *celsius);

/**
 * @brief Informa se a tensão na entrada analógica está dentro da janela confiável do ADC.
 *
 * @param mv Tensão em mV.
 * @return true se `SENS_ADC_MV_MIN_VALIDO` <= `mv` <= `SENS_ADC_MV_MAX_VALIDO`; false fora da
 *         janela ou se `mv` for NaN.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 */
bool sensors_adc_mv_valido(float mv);

#ifdef __cplusplus
}
#endif
