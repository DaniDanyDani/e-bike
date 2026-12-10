/*
 * ============================================================================
 *  sensors.c  -  Implementação dos sensores lidos por consulta periódica:
 *                inclinação (KY-020) e temperatura (NTC ou LM35, por ADC)
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Único arquivo do firmware que acessa o GPIO da inclinação e o ADC do
 *    sensor de temperatura. Contém duas camadas:
 *      - lógica pura (divisor de tensão, modelo Beta, LM35, polaridade,
 *        filtro anti-ressalto por contagem, janela de tensão válida): sem
 *        hardware, testada sem a placa (grupo `[logica]`);
 *      - driver fino (GPIO, ADC *oneshot* e calibração): testado com a
 *        placa (grupos `[hw]` e `[lab]`).
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhuma task nem ISR própria (biblioteca passiva). O código executa no
 *    contexto da task chamadora: `app_main` (`sensors_init`), Task
 *    Inclinação (`sensors_inclinacao_ler_bruto` e filtro) e Task
 *    Assistência (`sensors_temperatura_ler` e filtro do botão).
 *
 *  RECURSOS COMPARTILHADOS
 *  +------------------+--------------------------+--------------------------+------------------------------+------------------------------+
 *  | Recurso          | Tipo                     | Quem escreve             | Quem lê                      | Proteção                     |
 *  +------------------+--------------------------+--------------------------+------------------------------+------------------------------+
 *  | `s_inicializado` | `bool` static            | `sensors_init`,          | `esta_inicializado` (chamada | seção crítica `s_mux`        |
 *  |                  |                          | `sensors_deinit`         | por todas as funções com     | (`portMUX`)                  |
 *  |                  |                          |                          | hardware)                    |                              |
 *  | `s_adc`          | `adc_oneshot_unit_       | `sensors_init`,          | `sensors_ntc_ler_mv`         | escrito só fora do estado    |
 *  |                  | handle_t` static         | `sensors_deinit`         |                              | inicializado (contrato)      |
 *  | `s_cali`         | `adc_cali_handle_t`      | `sensors_init`,          | `sensors_ntc_ler_mv`         | idem; leitor único (o handle |
 *  |                  | static                   | `sensors_deinit`         |                              | não é seguro entre tasks)    |
 *  | `s_canal`        | `adc_channel_t` static   | `sensors_init`           | `sensors_ntc_ler_mv`         | idem                         |
 *  | `s_mux`          | `portMUX_TYPE`           | inicializado             | `esta_inicializado`,         | é o próprio mecanismo        |
 *  |                  |                          | estaticamente            | `sensors_init`,              |                              |
 *  |                  |                          |                          | `sensors_deinit`             |                              |
 *  | ADC1             | periférico               | `sensors_init`,          | `sensors_ntc_ler_mv`         | *mutex* interno do driver    |
 *  |                  |                          | `sensors_deinit`         |                              | (`adc_oneshot_read`)         |
 *  | GPIO inclinação  | periférico               | `sensors_init`,          | `sensors_inclinacao_ler_     | leitor único: Task           |
 *  |                  |                          | `sensors_deinit`         | bruto`                       | Inclinação                   |
 *  +------------------+--------------------------+--------------------------+------------------------------+------------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    API pública em include/sensors.h; constantes internas em
 *    private_include/sensors_private.h. Nenhuma fila (*queue*) nem exclusão
 *    mútua (*mutex*) própria. Chamadores em produção (obtidos por busca):
 *      - main.c             : `sensors_init`.
 *      - task_inclinacao.c  : `sensors_inclinacao_ler_bruto`,
 *                             `sensors_debounce_init`, `sensors_debounce_passo`.
 *      - task_assistencia.c : `sensors_temperatura_ler`,
 *                             `sensors_debounce_init`, `sensors_debounce_passo`.
 *      - sensors_irq.c      : `sensors_nivel_para_ativo`.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - Nenhuma função com hardware pode ser chamada de ISR: `adc_oneshot_read`
 *      usa *mutex* interno, e o log não é seguro nesse contexto. As funções
 *      puras podem ser chamadas de qualquer contexto.
 *    - `sensors_init` e `sensors_deinit` não podem executar de forma
 *      concorrente com as leituras (os handles do ADC não são protegidos
 *      por trava; apenas a flag `s_inicializado` o é).
 *    - Nenhuma seção crítica em `s_mux` contém chamada de driver ou de log.
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_check.h"
#include "esp_log.h"

#include "sensors.h"
#include "sensors_private.h"

/* ---------------------------------------------------------------------------
 * Identificador (TAG) do módulo no sistema de log. Constante; somente
 * leitura. Usado também pelos testes em `esp_log_level_set("sensors", ...)`.
 *
 * Níveis de log deste módulo (justificativa):
 *   ESP_LOGI : init (evento raro, marco da partida).
 *   ESP_LOGW : uso indevido mas inofensivo (init duplo, deinit sem init).
 *   ESP_LOGE : falha real de hardware ou de driver (ADC em uso, canal
 *              inválido), emitida pelas macros ESP_RETURN_ON_ERROR e
 *              ESP_GOTO_ON_ERROR.
 *   ESP_LOGD : leitura de temperatura inválida (sensor desconectado ou valor
 *              implausível). Nível de depuração por decisão de projeto: a
 *              Task Assistência lê a temperatura a cada 1000 ms, e um aviso
 *              em INFO ou WARN a cada leitura sobrecarregaria o console; cabe
 *              ao chamador decidir, pelo código de erro, se a falha vira
 *              alerta.
 * ------------------------------------------------------------------------- */
static const char *TAG = "sensors";

/* ---------------------------------------------------------------------------
 * Verificação de pino repetido entre os dois sensores deste arquivo, em
 * tempo de compilação. A colisão com os sensores por interrupção é
 * verificada em sensors_irq.c; com os atuadores, em main.c.
 * ------------------------------------------------------------------------- */
_Static_assert(CONFIG_BIKE_GPIO_INCLINACAO != CONFIG_BIKE_GPIO_NTC_ADC,
    "Inclinacao e NTC configurados no mesmo GPIO");

/* ---------------------------------------------------------------------------
 * Atenuação do ADC.
 *   NTC (padrão): 12 dB, a faixa de entrada mais larga (até cerca de 3,1 V).
 *   Com VCC = 3,3 V e o NTC perto de 25 °C, a saída do divisor fica em
 *   cerca de 1,65 V, no meio da escala; com atenuação menor, o ADC
 *   saturaria.
 *   LM35: 2,5 dB. A saída do LM35 é baixa (10 mV/°C) e a atenuação menor dá
 *   mais exatidão em baixa tensão (entrada até cerca de 1,25 V).
 * `KELVIN_OFFSET`: conversão entre °C e K (0 °C = 273,15 K).
 * ------------------------------------------------------------------------- */
#ifdef CONFIG_BIKE_TEMP_SENSOR_LM35
#define SENS_ADC_ATEN    ADC_ATTEN_DB_2_5   /* saída do LM35 até ~1,25 V, mais exata em baixa tensão */
#else
#define SENS_ADC_ATEN    ADC_ATTEN_DB_12
#endif
#define KELVIN_OFFSET    273.15f

/* ---------------------------------------------------------------------------
 * Estado interno e seção crítica (`portMUX`).
 *
 * Justificativa de projeto:
 *   - `portMUX_TYPE` é um *spinlock*: `portENTER_CRITICAL` desabilita as
 *     interrupções no núcleo atual e, se o outro núcleo detiver o lock,
 *     aguarda em giro até sua liberação. Protege `s_inicializado` contra
 *     acesso simultâneo dos dois núcleos do ESP32 e funciona como barreira
 *     de memória: os handles escritos antes de `s_inicializado = true` ficam
 *     visíveis a quem lê a flag como true.
 *   - `portMUX`, e não exclusão mútua (*mutex*): a seção crítica dura uma
 *     leitura ou atribuição; o custo de um mutex (bloqueio, troca de
 *     contexto) seria desproporcional.
 *
 *   `s_mux`          : spinlock que protege `s_inicializado`.
 *   `s_inicializado` : true entre `sensors_init` e `sensors_deinit`. Escrito
 *                      por `sensors_init` e `sensors_deinit`; lido por
 *                      `esta_inicializado`. Protegido por `s_mux`.
 *   `s_adc`, `s_cali`: handles da unidade ADC1 e do esquema de calibração.
 *                      Escritos por `sensors_init` e `sensors_deinit`; lidos
 *                      por `sensors_ntc_ler_mv`.
 *   `s_canal`        : canal do ADC1 correspondente a `SENS_PIN_NTC`.
 *                      Escrito por `sensors_init`; lido por
 *                      `sensors_ntc_ler_mv`.
 *   Os três últimos não usam trava: são escritos somente enquanto a flag
 *   vale false e lidos somente depois de a flag valer true. Contrato:
 *   `sensors_init` e `sensors_deinit` não podem executar de forma
 *   concorrente com leituras. O handle de calibração não é seguro para uso
 *   por várias tasks (documentação do ESP-IDF): um único leitor de
 *   temperatura (Task Assistência).
 * ------------------------------------------------------------------------- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_inicializado = false;
static adc_oneshot_unit_handle_t s_adc  = NULL;
static adc_cali_handle_t         s_cali = NULL;
static adc_channel_t             s_canal;

/**
 * @brief Informa se `sensors_init` já foi executada com sucesso.
 *
 * @return true se o módulo está inicializado; false caso contrário.
 *
 * @par Contexto de execução
 * Task chamadora das funções da API. Não bloqueia (seção crítica de uma
 * leitura). Não deve ser chamada de ISR (usa `portENTER_CRITICAL`, e não a
 * variante `_ISR`).
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a leitura de `s_inicializado`, escrito por
 *   `sensors_init` e `sensors_deinit`.
 *
 * @par Chamada por
 * sensors.c: `sensors_init`, `sensors_deinit`, `sensors_inclinacao_ler_bruto`,
 * `sensors_ntc_ler_mv`.
 */
static bool esta_inicializado(void) {
    portENTER_CRITICAL(&s_mux);
    bool v = s_inicializado;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

/* ============================================================================
 *  Lógica pura
 * ========================================================================== */

/**
 * @brief Devolve os parâmetros do divisor e do NTC preenchidos a partir do menuconfig.
 *
 * O Kconfig não possui tipo real; por isso o offset é configurado em décimos
 * de grau (`CONFIG_BIKE_NTC_OFFSET_DECI_C`) e dividido por 10 aqui.
 *
 * @return Estrutura com `vcc_mv`, `r_fixo_ohms`, `r0_ohms`, `t0_c`, `beta`,
 *         `ntc_no_lado_alto` e `offset_c` (em °C).
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (somente constantes de compilação).
 *
 * @par Chamada por
 * sensors.c: `sensors_temperatura_ler` (modo NTC). Testes: test_sensors.c
 * ("params_padrao reflete o menuconfig..." e teste `[lab]` de impressão).
 */
sensors_ntc_params_t sensors_ntc_params_padrao(void) {
    const sensors_ntc_params_t p = {
        .vcc_mv           = (float)CONFIG_BIKE_NTC_VCC_MV,
        .r_fixo_ohms      = (float)CONFIG_BIKE_NTC_R_FIXO_OHMS,
        .r0_ohms          = (float)CONFIG_BIKE_NTC_R0_OHMS,
        .t0_c             = (float)CONFIG_BIKE_NTC_T0_C,
        .beta             = (float)CONFIG_BIKE_NTC_BETA,
        .ntc_no_lado_alto = SENSORS_NTC_NO_LADO_ALTO,
        .offset_c         = (float)CONFIG_BIKE_NTC_OFFSET_DECI_C / 10.0f,
    };
    return p;
}

/**
 * @brief Converte a tensão de saída do LM35 (mV) em temperatura (°C), somando o offset de calibração.
 *
 * Fórmula: T = mV / `SENSORS_LM35_MV_POR_GRAU` + `offset_c`.
 *
 * @param mv Tensão de saída do LM35, em mV (>= 0).
 * @param offset_c Correção de calibração, em °C.
 * @return Temperatura em °C; NaN se `mv` for NaN, infinito ou negativo.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 *
 * @par Chamada por
 * sensors.c: `sensors_temperatura_ler` (modo LM35). Testes: test_sensors.c
 * (casos "lm35: ...", grupo `[logica]`).
 */
float sensors_lm35_mv_para_celsius(float mv, float offset_c) {
    /* isfinite detecta NaN e infinito; a outra condição, tensão negativa. */
    if (!isfinite(mv) || mv < 0.0f) {
        return NAN;
    }
    return (mv / SENSORS_LM35_MV_POR_GRAU) + offset_c;
}

/**
 * @brief Calcula a resistência do NTC (Ω) a partir da tensão de saída do divisor (mV).
 *
 * Topologias (escolhidas por `p->ntc_no_lado_alto`):
 *   - NTC no lado alto: VCC -> NTC -> saída -> Rfixo -> GND,
 *     Vout = Vcc x Rf / (Rf + Rntc), logo Rntc = Rf x (Vcc - Vout) / Vout;
 *   - NTC no lado baixo: VCC -> Rfixo -> saída -> NTC -> GND,
 *     Vout = Vcc x Rntc / (Rf + Rntc), logo Rntc = Rf x Vout / (Vcc - Vout).
 * As condições de validade são escritas na forma negada (`!(mv > 0)` em vez
 * de `mv <= 0`) porque qualquer comparação com NaN é falsa: a forma negada
 * rejeita também NaN.
 *
 * @param mv Tensão na saída do divisor, em mV; válida no intervalo aberto (0, `vcc_mv`).
 * @param p Parâmetros do divisor (pertence ao chamador; somente leitura).
 * @return Resistência em Ω; NaN se `p` for NULL, `mv` <= 0 (pino em curto), `mv` >= `vcc_mv`
 *         (pino aberto ou saturado) ou `mv` for NaN.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 *
 * @par Chamada por
 * sensors.c: `sensors_ntc_mv_para_celsius`. Testes: test_sensors.c (casos
 * "resistencia: ..." e teste `[lab]` de impressão).
 */
float sensors_ntc_resistencia_ohms(float mv, const sensors_ntc_params_t *p) {
    /* "!(x > 0)" em vez de "x <= 0": a forma negada também captura NaN, pois
     * qualquer comparação com NaN é falsa. */
    if (p == NULL || !(mv > 0.0f) || !(mv < p->vcc_mv)) {
        return NAN;     /* 0 mV = pino em curto; >= VCC = pino aberto/saturado */
    }
    if (p->ntc_no_lado_alto) {
        /* VCC -> NTC -> (saída) -> Rfixo -> GND :  Vout = Vcc * Rf / (Rf + Rntc) */
        return p->r_fixo_ohms * (p->vcc_mv - mv) / mv;
    }
    /* VCC -> Rfixo -> (saída) -> NTC -> GND :  Vout = Vcc * Rntc / (Rf + Rntc) */
    return p->r_fixo_ohms * mv / (p->vcc_mv - mv);
}

/**
 * @brief Converte a resistência do NTC em temperatura (°C) pelo modelo Beta, sem aplicar o offset.
 *
 * Modelo Beta: 1/T = 1/T0 + (1/B) x ln(R/R0), com T e T0 em kelvin. O
 * modelo é adequado em faixa moderada (aproximadamente 0 °C a 100 °C); fora
 * dela, a equação de Steinhart-Hart com três coeficientes é mais precisa.
 * Um resultado 1/T não positivo é rejeitado.
 *
 * @param r_ntc_ohms Resistência do NTC, em Ω (> 0).
 * @param p Parâmetros do NTC (pertence ao chamador; somente leitura); `r0_ohms` e `beta` devem ser > 0.
 * @return Temperatura em °C; NaN se `p` for NULL, se `r_ntc_ohms`, `r0_ohms` ou `beta` não forem
 *         positivos (inclusive NaN) ou se 1/T não for positivo.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 *
 * @par Chamada por
 * sensors.c: `sensors_ntc_mv_para_celsius`. Testes: test_sensors.c (casos
 * "celsius: ...").
 */
float sensors_ntc_resistencia_para_celsius(float r_ntc_ohms, const sensors_ntc_params_t *p) {
    if (p == NULL || !(r_ntc_ohms > 0.0f) || !(p->r0_ohms > 0.0f) || !(p->beta > 0.0f)) {
        return NAN;
    }
    /* Modelo Beta:  1/T = 1/T0 + (1/B) * ln(R/R0), com T em kelvin.
     * Adequado em faixa moderada (aprox. 0-100 °C). Fora dela, a equação
     * completa de Steinhart-Hart com 3 coeficientes é mais precisa. */
    const float t0_k = p->t0_c + KELVIN_OFFSET;
    const float inv_t = (1.0f / t0_k) + (logf(r_ntc_ohms / p->r0_ohms) / p->beta);
    if (!(inv_t > 0.0f)) {
        return NAN;
    }
    return (1.0f / inv_t) - KELVIN_OFFSET;
}

/**
 * @brief Converte a tensão do divisor (mV) em temperatura (°C): resistência, modelo Beta e offset.
 *
 * Um NaN produzido em qualquer etapa se propaga ao resultado (NaN + offset
 * continua NaN).
 *
 * @param mv Tensão na saída do divisor, em mV.
 * @param p Parâmetros do NTC (pertence ao chamador; somente leitura); NULL resulta em NaN.
 * @return Temperatura em °C, já com `p->offset_c`; NaN se a entrada for inválida.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 *
 * @par Chamada por
 * sensors.c: `sensors_temperatura_ler` (modo NTC). Testes: test_sensors.c
 * (casos "mv_para_celsius: ..." e teste `[lab]` de impressão).
 */
float sensors_ntc_mv_para_celsius(float mv, const sensors_ntc_params_t *p) {
    const float r = sensors_ntc_resistencia_ohms(mv, p);
    /* NaN se propaga sozinho: NaN + offset continua NaN. */
    return sensors_ntc_resistencia_para_celsius(r, p) + ((p != NULL) ? p->offset_c : 0.0f);
}

/**
 * @brief Converte o nível do pino (0 ou 1) em "ativo?", dada a polaridade.
 *
 * @param nivel Nível lido do pino (0 = baixo; qualquer outro valor = alto).
 * @param ativo_alto true se o nível alto significa "ativo".
 * @return true se o sinal está ativo.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 *
 * @par Chamada por
 * sensors.c: `sensors_inclinacao_ler_bruto`; sensors_irq.c:
 * `isr_entrada_digital` (contexto: ISR), `sensors_freio_acionado`,
 * `sensors_botao_pressionado`. Testes: test_sensors.c.
 */
bool sensors_nivel_para_ativo(int nivel, bool ativo_alto) {
    return ((nivel != 0) == ativo_alto);
}

/**
 * @brief Inicializa o filtro anti-ressalto com o valor estável indicado e contagem zero.
 *
 * @param d Filtro (pertence ao chamador, em geral variável local da task); NULL é ignorado.
 * @param inicial Valor estável inicial.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum: escreve apenas na estrutura do chamador.
 *
 * @par Chamada por
 * task_inclinacao.c: `task_inclinacao` (filtro da inclinação);
 * task_assistencia.c: `task_assistencia` (filtro do botão). Testes:
 * test_sensors.c (casos "debounce: ..." e `[lab]`).
 */
void sensors_debounce_init(sensors_debounce_t *d, bool inicial) {
    if (d == NULL) { return; }
    d->estavel   = inicial;
    d->candidato = inicial;
    d->contagem  = 0;
}

/**
 * @brief Alimenta o filtro com uma leitura bruta e devolve o valor estável.
 *
 * Algoritmo: (1) leitura igual ao valor estável descarta o candidato e zera
 * a contagem; (2) leitura diferente do candidato atual torna-se novo
 * candidato, com contagem 1; leitura igual ao candidato incrementa a
 * contagem, saturada em `UINT8_MAX`; (3) com contagem >= `necessarias`, o
 * candidato é confirmado como estável. A filtragem é por contagem de
 * amostras, sem espera bloqueante; o mesmo número de leituras é exigido nos
 * dois sentidos.
 *
 * @param d Filtro (pertence ao chamador).
 * @param leitura_bruta Leitura atual, sem filtro.
 * @param necessarias Leituras consecutivas exigidas para confirmar a mudança; 0 ou 1 = sem filtro.
 * @return Valor estável após a leitura; false se `d` for NULL.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum: lê e escreve apenas a estrutura do chamador.
 *
 * @par Chamada por
 * task_inclinacao.c: `task_inclinacao` (com
 * `CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO`); task_assistencia.c:
 * `amostrar_botao` (com `ASSIST_BOTAO_AMOSTRAS`). Testes: test_sensors.c.
 */
bool sensors_debounce_passo(sensors_debounce_t *d, bool leitura_bruta, uint8_t necessarias) {
    if (d == NULL) { return false; }

    if (leitura_bruta == d->estavel) {
        /* Retorno ao valor estável: o candidato era ruído e é descartado. */
        d->candidato = d->estavel;
        d->contagem  = 0;
        return d->estavel;
    }
    if (leitura_bruta != d->candidato) {
        d->candidato = leitura_bruta;     /* novo candidato: recomeça a contagem */
        d->contagem  = 1;
    } else if (d->contagem < UINT8_MAX) {
        d->contagem++;                    /* saturação: evita estouro do uint8 */
    }
    if (d->contagem >= necessarias) {
        d->estavel  = d->candidato;       /* confirmado */
        d->contagem = 0;
    }
    return d->estavel;
}

/**
 * @brief Informa se a tensão na entrada analógica está dentro da janela confiável do ADC.
 *
 * A expressão é escrita na forma afirmativa: com NaN as duas comparações são
 * falsas e o resultado é false (inválido), o comportamento desejado.
 *
 * @param mv Tensão em mV.
 * @return true se `SENS_ADC_MV_MIN_VALIDO` (250 mV) <= `mv` <= `SENS_ADC_MV_MAX_VALIDO`
 *         (3100 mV); false caso contrário ou se `mv` for NaN.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 *
 * @par Chamada por
 * sensors.c: `sensors_temperatura_ler`. Testes: test_sensors.c (casos
 * "adc_mv_valido: ...").
 */
bool sensors_adc_mv_valido(float mv) {
    /* Forma afirmativa: com NaN as duas comparações são falsas, e o
     * resultado é false (inválido), o comportamento desejado. */
    return (mv >= SENS_ADC_MV_MIN_VALIDO) && (mv <= SENS_ADC_MV_MAX_VALIDO);
}

/* ============================================================================
 *  Driver fino
 * ========================================================================== */

/**
 * @brief Configura o GPIO da inclinação, reserva o ADC1, configura o canal do sensor de temperatura e cria a calibração.
 *
 * Ordem de operações: (1) GPIO da inclinação como entrada, sem interrupção;
 * (2) unidade e canal do ADC a partir de `SENS_PIN_NTC`, exigindo o ADC1;
 * (3) unidade ADC1 em modo *oneshot* e configuração do canal com a
 * atenuação `SENS_ADC_ATEN`; (4) esquema de calibração *line fitting*;
 * (5) publicação dos handles e marcação de `s_inicializado`, por último,
 * para que nenhuma leitura seja aceita antes de o hardware estar pronto.
 * Em falha após a criação da unidade ADC, a unidade é liberada (caminho
 * `falha`), para que um novo `sensors_init` não encontre o ADC1 reservado.
 *
 * Justificativa de projeto (ADC *oneshot*): uma conversão sob demanda a cada
 * leitura. O modo contínuo (DMA) serve à amostragem rápida e ininterrupta
 * (áudio, vibração); para uma temperatura lida a 1 Hz seria desperdício de
 * DMA e de complexidade. O ADC2 é recusado porque é compartilhado com o
 * Wi-Fi (previsto para a telemetria por MQTT), com o qual a leitura passaria
 * a falhar com ESP_ERR_TIMEOUT.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se já inicializado; erro de `gpio_config`;
 *         ESP_ERR_NOT_FOUND se o pino não for de ADC ou se o ADC1 já estiver reservado;
 *         ESP_ERR_INVALID_ARG se o pino pertencer ao ADC2; ESP_ERR_NO_MEM; ou erro de
 *         configuração do canal ou da calibração.
 *
 * @par Contexto de execução
 * `app_main` (passo 4 da partida, após `actuators_init` e antes de
 * `sensors_irq_init`) ou fixture de teste. Não bloqueia. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): tomado em `esta_inicializado` e para escrever
 *   `s_inicializado = true`.
 * - `s_adc`, `s_cali`, `s_canal`: escritos antes da marcação da flag
 *   (contrato: sem leituras concorrentes).
 * - ADC1: reservado por `adc_oneshot_new_unit` até `sensors_deinit`.
 *
 * @par Efeitos colaterais
 * Configuração de GPIO e do ADC1. `ESP_LOGW` em init duplo; `ESP_LOGE` (via
 * macros `ESP_RETURN_ON_*`/`ESP_GOTO_ON_ERROR`) em falha de driver;
 * `ESP_LOGI` com o resumo da configuração em sucesso.
 *
 * @par Chamada por
 * main.c: `app_main`. Testes: test_sensors.c (`setUp` e grupo `[hw]`);
 * test_fixture.c do tasks (`setUp`).
 */
esp_err_t sensors_init(void) {
    if (esta_inicializado()) {
        ESP_LOGW(TAG, "init chamado mais de uma vez");
        return ESP_ERR_INVALID_STATE;
    }

    /* Todas as variáveis no início: o "goto falha" abaixo salta para frente,
     * e saltar sobre declarações com inicializador é fonte de aviso e de
     * defeito em C. */
    esp_err_t ret = ESP_OK;
    adc_oneshot_unit_handle_t adc  = NULL;
    adc_cali_handle_t         cali = NULL;
    adc_unit_t    unidade;
    adc_channel_t canal;

    /* 1) KY-020: entrada digital simples. */
    const gpio_config_t gpio_cfg = {
        .pin_bit_mask = 1ULL << SENS_PIN_INCLINACAO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = SENS_INCL_PULLUP ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,   /* consulta periódica; interrupções ficam em sensors_irq.c */
    };
    ESP_RETURN_ON_ERROR(gpio_config(&gpio_cfg), TAG, "gpio_config falhou (inclinacao)");

    /* 2) Unidade e canal do ADC a partir do GPIO do menuconfig.
     * Falha com ESP_ERR_NOT_FOUND se o pino não for um pad de ADC. */
    ESP_RETURN_ON_ERROR(adc_oneshot_io_to_channel(SENS_PIN_NTC, &unidade, &canal),
        TAG, "GPIO %d nao e um pad de ADC", SENS_PIN_NTC);
    /* Exige-se o ADC1: o ADC2 é compartilhado com o Wi-Fi (previsto para a
     * telemetria por MQTT), e a leitura passaria a falhar com ESP_ERR_TIMEOUT. */
    ESP_RETURN_ON_FALSE(unidade == ADC_UNIT_1, ESP_ERR_INVALID_ARG, TAG,
        "GPIO %d esta no ADC2; use um pino do ADC1 (32-39)", SENS_PIN_NTC);

    /* 3) ADC oneshot: uma conversão sob demanda a cada leitura. O modo
     * contínuo (DMA) serve à amostragem rápida e ininterrupta (áudio,
     * vibração); para uma temperatura lida a poucos Hz seria desperdício de
     * DMA e de complexidade.
     * Pode falhar: ESP_ERR_NOT_FOUND se o ADC1 já estiver reservado;
     * ESP_ERR_NO_MEM. */
    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&unit_cfg, &adc), TAG, "adc_oneshot_new_unit falhou");

    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = SENS_ADC_ATEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_GOTO_ON_ERROR(adc_oneshot_config_channel(adc, canal, &chan_cfg),
        falha, TAG, "adc_oneshot_config_channel falhou");

    /* 4) Calibração: converte o código bruto (0..4095) em mV com os valores
     * de fábrica gravados em eFuse. O Vref real do ESP32 varia entre cerca de
     * 1000 e 1200 mV de um chip para outro; sem calibração, o erro passa de
     * 5 %. Sem eFuse gravado, o driver usa `default_vref` como estimativa. */
    const adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id     = ADC_UNIT_1,
        .atten       = SENS_ADC_ATEN,
        .bitwidth    = ADC_BITWIDTH_DEFAULT,
        .default_vref = SENS_ADC_VREF_PADRAO_MV,
    };
    ESP_GOTO_ON_ERROR(adc_cali_create_scheme_line_fitting(&cali_cfg, &cali),
        falha, TAG, "calibracao do ADC falhou");

    s_adc   = adc;
    s_cali  = cali;
    s_canal = canal;
    portENTER_CRITICAL(&s_mux);
    s_inicializado = true;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "inicializado: inclinacao=GPIO%d (ativo %s), NTC=GPIO%d (ADC1 canal %d), %d amostras",
        (int)SENS_PIN_INCLINACAO, SENSORS_INCLINACAO_ATIVO_ALTO ? "alto" : "baixo",
        SENS_PIN_NTC, (int)canal, CONFIG_BIKE_NTC_AMOSTRAS);
    return ESP_OK;

falha:
    /* Desfaz o que foi criado antes do erro, para não reter o ADC1 (um novo
     * init falharia com ESP_ERR_NOT_FOUND). */
    (void)adc_oneshot_del_unit(adc);
    return ret;
}

/**
 * @brief Libera a calibração, a unidade ADC1 e o pino da inclinação (operação simétrica a `sensors_init`).
 *
 * Ordem de operações: (1) marca o módulo como não inicializado, para que
 * leituras posteriores falhem com ESP_ERR_INVALID_STATE em vez de usar um
 * handle em destruição; (2) remove o esquema de calibração e a unidade ADC;
 * (3) restaura o pino da inclinação (`gpio_reset_pin`). Neste componente
 * `gpio_reset_pin` é seguro, pois o pino é de entrada; no actuators ele é
 * evitado porque habilita o pull-up e poderia acionar o relé.
 *
 * @return ESP_OK; ESP_ERR_INVALID_STATE se não inicializado; ou o erro da remoção da
 *         calibração (prioritário) ou da unidade ADC.
 *
 * @par Contexto de execução
 * Task chamadora (fixtures de teste; o firmware não a chama). Não bloqueia.
 * Não pode ser chamada de ISR nem de forma concorrente com leituras.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): tomado em `esta_inicializado` e para escrever
 *   `s_inicializado = false`.
 * - `s_adc`, `s_cali`: zerados após a liberação.
 *
 * @par Efeitos colaterais
 * Libera o ADC1 e restaura o GPIO da inclinação. `ESP_LOGW` em deinit sem
 * init.
 *
 * @par Chamada por
 * Testes: test_sensors.c (`setUp`, `tearDown` e grupo `[hw]`);
 * test_fixture.c do tasks (`fixture_desmontar_tudo`); test_task_inclinacao.c
 * (teste de falha de leitura).
 */
esp_err_t sensors_deinit(void) {
    if (!esta_inicializado()) {
        ESP_LOGW(TAG, "deinit chamado sem init");
        return ESP_ERR_INVALID_STATE;
    }
    /* Marca primeiro: leituras que cheguem agora falham com INVALID_STATE
     * em vez de usar um handle em destruição. */
    portENTER_CRITICAL(&s_mux);
    s_inicializado = false;
    portEXIT_CRITICAL(&s_mux);

    const esp_err_t r_cali = adc_cali_delete_scheme_line_fitting(s_cali);
    const esp_err_t r_adc  = adc_oneshot_del_unit(s_adc);
    s_cali = NULL;
    s_adc  = NULL;

    /* gpio_reset_pin é seguro aqui (pino de ENTRADA; no actuators é evitado
     * porque habilita o pull-up e poderia ligar o relé). Libera o pino. */
    (void)gpio_reset_pin(SENS_PIN_INCLINACAO);

    return (r_cali != ESP_OK) ? r_cali : r_adc;
}

/**
 * @brief Lê o sensor de inclinação sem filtro anti-ressalto, aplicando a polaridade configurada.
 *
 * @param inclinado Destino do resultado (pertence ao chamador): true se inclinado.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `inclinado` for NULL; ESP_ERR_INVALID_STATE sem init.
 *
 * @par Contexto de execução
 * Task Inclinação (leitor único, a cada `INCLINACAO_PERIODO_MS` = 200 ms).
 * Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): tomado em `esta_inicializado`.
 * - GPIO da inclinação (somente leitura).
 *
 * @par Efeitos colaterais
 * `ESP_LOGE` (via `ESP_RETURN_ON_FALSE`) em ponteiro nulo ou uso sem init.
 *
 * @par Chamada por
 * task_inclinacao.c: `task_inclinacao` (contexto: task). Testes:
 * test_sensors.c (grupos `[hw]` e `[lab]`).
 */
esp_err_t sensors_inclinacao_ler_bruto(bool *inclinado) {
    ESP_RETURN_ON_FALSE(inclinado != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
        "sensors_init() nao foi chamado");
    *inclinado = sensors_nivel_para_ativo(gpio_get_level(SENS_PIN_INCLINACAO),
        SENSORS_INCLINACAO_ATIVO_ALTO);
    return ESP_OK;
}

/**
 * @brief Lê a tensão na entrada analógica, em mV calibrados, como média de `CONFIG_BIKE_NTC_AMOSTRAS` conversões.
 *
 * Algoritmo: soma `CONFIG_BIKE_NTC_AMOSTRAS` leituras brutas, calcula a
 * média com arredondamento ao inteiro mais próximo e converte o resultado
 * em mV pela calibração. A média reduz o ruído do ADC do ESP32. Cada
 * conversão ocupa a CPU por alguns microssegundos à espera do periférico;
 * trata-se de consulta curta ao hardware, e não de espera ociosa entre
 * eventos.
 *
 * @param mv Destino do resultado, em mV (pertence ao chamador); só é escrito em sucesso.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `mv` for NULL; ESP_ERR_INVALID_STATE sem init;
 *         ESP_ERR_TIMEOUT se outro driver estiver usando o ADC; ou outro erro de
 *         `adc_oneshot_read`/`adc_cali_raw_to_voltage` (propagado sem retentativa).
 *
 * @par Contexto de execução
 * Task Assistência (via `sensors_temperatura_ler`) ou testes. Pode aguardar o
 * *mutex* interno de `adc_oneshot_read`. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): tomado em `esta_inicializado`.
 * - `s_adc`, `s_canal`: lidos (ADC1, com *mutex* interno do driver).
 * - `s_cali`: lido; handle não seguro entre tasks, daí o leitor único.
 *
 * @par Efeitos colaterais
 * `ESP_LOGE` (via macros `ESP_RETURN_ON_*`) em erro de argumento, de estado
 * ou de driver.
 *
 * @par Chamada por
 * sensors.c: `sensors_temperatura_ler`. Testes: test_sensors.c (grupos
 * `[hw]` e `[lab]`).
 */
esp_err_t sensors_ntc_ler_mv(float *mv) {
    ESP_RETURN_ON_FALSE(mv != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
        "sensors_init() nao foi chamado");

    /* Média de várias amostras: o ADC do ESP32 é ruidoso. adc_oneshot_read é
     * seguro entre tasks (usa mutex), mas NÃO pode ser chamado de ISR. Pode
     * falhar com ESP_ERR_TIMEOUT se outro driver estiver usando o ADC
     * (resultado inválido): o erro é propagado.
     * Cada leitura ocupa a CPU por alguns microssegundos à espera da
     * conversão: é uma consulta curta ao periférico, e não uma espera
     * ociosa entre eventos. */
    int soma = 0;
    for (int i = 0; i < CONFIG_BIKE_NTC_AMOSTRAS; i++) {
        int raw = 0;
        ESP_RETURN_ON_ERROR(adc_oneshot_read(s_adc, s_canal, &raw), TAG, "adc_oneshot_read falhou");
        soma += raw;
    }
    const int raw_medio = (soma + CONFIG_BIKE_NTC_AMOSTRAS / 2) / CONFIG_BIKE_NTC_AMOSTRAS; /* arredonda */

    int tensao_mv = 0;
    ESP_RETURN_ON_ERROR(adc_cali_raw_to_voltage(s_cali, raw_medio, &tensao_mv),
        TAG, "adc_cali_raw_to_voltage falhou");
    *mv = (float)tensao_mv;
    return ESP_OK;
}

/**
 * @brief Lê a temperatura em °C pelo sensor selecionado no menuconfig (NTC ou LM35), validando tensão e resultado.
 *
 * Ordem de operações: (1) lê a tensão (`sensors_ntc_ler_mv`); (2) rejeita
 * tensão fora da janela válida (`sensors_adc_mv_valido`); (3) converte em °C
 * pelo LM35 (`CONFIG_BIKE_TEMP_SENSOR_LM35`) ou pelo NTC (padrão); (4)
 * rejeita NaN e valores fora de `SENSORS_TEMP_MIN_C`..`SENSORS_TEMP_MAX_C`.
 * Justificativa: devolver uma temperatura calculada a partir de um pino
 * solto seria pior que um erro, pois o sistema confiaria em um número falso.
 *
 * @param celsius Destino do resultado, em °C (pertence ao chamador); só é escrito em sucesso.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `celsius` for NULL; ESP_ERR_INVALID_RESPONSE se a tensão
 *         estiver fora da janela válida ou se a temperatura for implausível; ou o erro de
 *         `sensors_ntc_ler_mv` (inclusive ESP_ERR_INVALID_STATE sem init).
 *
 * @par Contexto de execução
 * Task Assistência (leitor único, a cada `ASSIST_TEMP_PERIODO_MS` = 1000 ms,
 * quando nenhum leitor de temperatura é injetado na configuração da task).
 * Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Os mesmos de `sensors_ntc_ler_mv` (`s_mux`, `s_adc`, `s_canal`, `s_cali`).
 *
 * @par Efeitos colaterais
 * `ESP_LOGD` em leitura inválida (nível justificado junto a `TAG`);
 * `ESP_LOGE` (via macros) em erro de argumento ou de leitura.
 *
 * @par Chamada por
 * task_assistencia.c: `amostrar_temperatura` (contexto: task
 * `task_assistencia`). Testes: test_sensors.c (grupos `[hw]` e `[lab]`).
 */
esp_err_t sensors_temperatura_ler(float *celsius) {
    ESP_RETURN_ON_FALSE(celsius != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");

    float mv = 0.0f;
    ESP_RETURN_ON_ERROR(sensors_ntc_ler_mv(&mv), TAG, "leitura do NTC falhou");

    /* Falha de sensor: tensão fora da janela confiável do ADC. Devolver uma
     * temperatura calculada a partir de um pino solto seria PIOR que um
     * erro: o sistema confiaria em um número falso. */
    if (!sensors_adc_mv_valido(mv)) {
        ESP_LOGD(TAG, "NTC fora da faixa valida: %.0f mV (desconectado/curto/saturado?)", (double)mv);
        return ESP_ERR_INVALID_RESPONSE;
    }

    #ifdef CONFIG_BIKE_TEMP_SENSOR_LM35
        const float t = sensors_lm35_mv_para_celsius(mv, (float)CONFIG_BIKE_NTC_OFFSET_DECI_C / 10.0f);
    #else
        const sensors_ntc_params_t p = sensors_ntc_params_padrao();
        const float t = sensors_ntc_mv_para_celsius(mv, &p);
    #endif
    if (isnan(t) || t < SENSORS_TEMP_MIN_C || t > SENSORS_TEMP_MAX_C) {
        ESP_LOGD(TAG, "temperatura implausivel: %.1f C (%.0f mV)", (double)t, (double)mv);
        return ESP_ERR_INVALID_RESPONSE;
    }
    *celsius = t;
    return ESP_OK;
}
