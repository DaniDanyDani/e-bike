/*
 * ============================================================================
 *  test_sensors.c  -  Testes unitários dos sensores lidos por consulta
 *                     periódica (sensors.c) e fixture global do app de teste
 * ============================================================================
 *
 *  OBJETIVO DO GRUPO
 *    Verificar, de forma isolada, cada funcionalidade de sensors.c: as
 *    funções puras (divisor de tensão, modelo Beta, conversão completa,
 *    LM35, polaridade, filtro anti-ressalto, janela de tensão válida), o
 *    ciclo de vida do driver (init/deinit, uso antes do init, ponteiros
 *    nulos) e, com os módulos conectados, a calibração e a polaridade.
 *    Os testes puros usam parâmetros fixos (`params_teste`), independentes
 *    do menuconfig.
 *
 *  TAGS (executar por tag; "*" não é recomendado)
 *    `[sensors][logica]` (macro `TAG_LOGICA`): funções puras; não acessam
 *        hardware.
 *    `[sensors][hw]` (macro `TAG_HW`): driver com a placa; não exigem
 *        sensor conectado.
 *    `[sensors][lab]` (macro `TAG_LAB`): exigem os sensores conectados e
 *        interação humana (aquecer o NTC, inclinar o KY-020); servem para
 *        calibrar e validar polaridade e fiação.
 *
 *  PRECONDIÇÕES DE HARDWARE
 *    - `[logica]`: apenas a placa ESP32 conectada pela USB.
 *    - `[hw]`: apenas a placa. Se o KY-020 estiver conectado (GPIO 33,
 *      padrão do menuconfig), deve permanecer imóvel durante o teste de
 *      inclinação.
 *    - `[lab]`: KY-020 no GPIO da inclinação (padrão 33) e sensor de
 *      temperatura no GPIO do ADC (padrão 34), alimentados com 3,3 V.
 *
 *  FIXTURE (`setUp` e `tearDown`, compartilhada por todos os TEST_CASE do
 *  app, inclusive os de test_sensors_irq.c)
 *    Montagem (`setUp`): (1) silencia o log de "sensors"; (2) `sensors_deinit`
 *    defensivo, para partir de estado conhecido mesmo após um teste que
 *    falhou no meio; (3) restaura o log; (4) `sensors_init`.
 *    Desmontagem (`tearDown`): (1) `irq_teste_encerrar` (ISRs e fila, se
 *    algum teste de interrupção os criou); (2) `sensors_deinit` com o log
 *    silenciado, liberando o ADC1 e o pino.
 *
 *  PADRÃO
 *    Arrange -> Act -> Assert.
 *
 *  O QUE CADA TEST_CASE VERIFICA (52 casos: 38 `[logica]`, 8 `[hw]`, 6 `[lab]`)
 *    [logica] divisor de tensão -> resistência
 *      "resistencia: NTC no lado alto com metade de VCC vale o resistor fixo"
 *      "resistencia: NTC no lado baixo com metade de VCC vale o resistor fixo"
 *                                     ponto central das duas topologias.
 *      "resistencia: NTC no lado alto com 1100 mV vale 20 kohm"
 *      "resistencia: NTC no lado baixo com 1100 mV vale 5 kohm"
 *                                     ponto fora do centro, calculado à mão.
 *      "resistencia: as duas topologias sao espelhadas em VCC - mV"
 *                                     propriedade de simetria.
 *      "resistencia: entradas invalidas devolvem NaN"
 *                                     0 mV, negativo, = VCC, NaN, p NULL.
 *    [logica] resistência -> °C (modelo Beta)
 *      "celsius: R igual a R0 vale exatamente T0 (25 C)"
 *      "celsius: valor independente a 50 C (3588 ohm com Beta 3950)"
 *      "celsius: valor independente a 0 C (33620 ohm com Beta 3950)"
 *                                     valores de tabela, não circulares.
 *      "celsius: mais resistencia significa mais frio (monotonia)"
 *      "celsius: ida e volta (T -> R -> T) recupera a temperatura"
 *                                     -10 °C a 100 °C.
 *      "celsius: entradas invalidas devolvem NaN"
 *                                     R <= 0, NaN, p NULL, Beta 0.
 *    [logica] mV -> °C completo
 *      "mv_para_celsius: metade de VCC com R fixo = R0 vale 25 C"
 *      "mv_para_celsius: offset de calibracao e somado"
 *      "mv_para_celsius: NTC no lado alto, mais mV significa mais quente"
 *      "mv_para_celsius: NTC no lado baixo, mais mV significa mais frio"
 *                                     sentido da variação por topologia.
 *      "mv_para_celsius: tensao invalida devolve NaN"
 *      "params_padrao reflete o menuconfig (inclusive a unidade do offset)"
 *                                     offset em décimos de grau / 10.
 *    [logica] polaridade e filtro anti-ressalto
 *      "nivel_para_ativo: ativo-alto"
 *      "nivel_para_ativo: ativo-baixo"
 *      "debounce: init define o valor estavel inicial"
 *      "debounce: uma leitura divergente isolada nao muda o estado"
 *      "debounce: N leituras consecutivas confirmam a mudanca"
 *      "debounce: ruido alternado nunca muda o estado"
 *      "debounce: voltar ao valor estavel zera a contagem"
 *      "debounce: voltar tambem exige N leituras (simetria)"
 *      "debounce: necessarias 1 ou 0 equivale a sem filtro"
 *      "debounce: ponteiro NULL nao quebra"
 *    [hw] driver (não exige sensor conectado)
 *      "init duplo retorna INVALID_STATE"
 *      "deinit seguido de init permite reinicializar (libera o ADC1)"
 *      "deinit sem init retorna INVALID_STATE"
 *      "leituras antes do init retornam INVALID_STATE"
 *      "ponteiros NULL retornam INVALID_ARG"
 *      "inclinacao lida bate com o nivel do pino e a polaridade"
 *      "ntc_ler_mv devolve tensao dentro da faixa eletrica possivel"
 *                                     0 a VCC + 300 mV.
 *      "temperatura_ler devolve OK plausivel ou INVALID_RESPONSE, nunca lixo"
 *    [lab] exigem sensores conectados e interação humana
 *      "LAB: imprime mV, resistencia e temperatura (anote para calibrar)"
 *      "LAB: temperatura ambiente plausivel com o sensor ligado"
 *                                     entre 5 °C e 50 °C.
 *      "LAB: aquecer o NTC com o dedo faz a temperatura subir"
 *                                     detecta a topologia invertida.
 *      "LAB: em repouso a inclinacao e estavel e false"
 *                                     detecta polaridade invertida ou pino flutuante.
 *      "LAB: inclinar o sensor e confirmado pelo debounce"
 *      "LAB: inclinar o sensor muda a leitura para true"
 *    [logica] janela de tensão válida e LM35
 *      "adc_mv_valido: abaixo do minimo e invalido"
 *      "adc_mv_valido: no minimo exato e valido"
 *      "adc_mv_valido: no maximo exato e valido"
 *      "adc_mv_valido: acima do maximo e invalido"
 *      "adc_mv_valido: NaN e invalido"
 *      "adc_mv_valido: REGRESSAO 142 mV (pino aberto medido) e invalido"
 *                                     ignorado no modo LM35.
 *      "lm35: 250 mV valem 25 C"
 *      "lm35: 1000 mV valem 100 C"
 *      "lm35: o offset de calibracao e somado"
 *      "lm35: tensao negativa, NaN e infinito devolvem NaN"
 *
 *  Comportamento esperado em execução e restrições de uso: final do arquivo.
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "unity.h"

#include "sensors.h"
#include "sensors_private.h"
#include "test_common.h"

/* Tags do menu do Unity: permitem executar cada grupo separadamente. */
#define TAG_LOGICA  "[sensors][logica]"
#define TAG_HW      "[sensors][hw]"
#define TAG_LAB     "[sensors][lab]"

/* ---------------------------------------------------------------------------
 * Constantes dos testes de bancada (`[lab]`).
 *   LAB_PERIODO_MS        : intervalo entre leituras de temperatura (500 ms).
 *   LAB_JANELA_MS         : tempo concedido à interação humana (8000 ms).
 *   LAB_DELTA_AQUECER_C   : elevação mínima exigida ao aquecer o NTC com os
 *                           dedos (1,0 °C); o contato com a pele costuma
 *                           elevar a temperatura em mais de 1 °C em 8 s.
 *   LAB_TEMP_AMBIENTE_MIN/MAX : faixa plausível de temperatura ambiente
 *                           (5 °C a 50 °C).
 *   LAB_PERIODO_TILT_MS   : intervalo entre leituras da inclinação (100 ms).
 *   LAB_AMOSTRAS_PRINT    : linhas impressas no teste de calibração (5).
 * ------------------------------------------------------------------------- */
#define LAB_PERIODO_MS        500
#define LAB_JANELA_MS         8000
#define LAB_DELTA_AQUECER_C   1.0f      /* contato com os dedos: mais de 1 °C em 8 s */
#define LAB_TEMP_AMBIENTE_MIN 5.0f
#define LAB_TEMP_AMBIENTE_MAX 50.0f
#define LAB_PERIODO_TILT_MS   100
#define LAB_AMOSTRAS_PRINT    5

/**
 * @brief Devolve parâmetros fixos de NTC para os testes puros, independentes do menuconfig.
 *
 * Valores: VCC 3300 mV, resistor fixo e R0 de 10000 Ω, T0 25 °C, Beta
 * 3950 K, offset 0. A independência do menuconfig impede que um ajuste de
 * calibração (R_FIXO, BETA) quebre os testes `[logica]`.
 *
 * @param no_lado_alto Topologia do divisor (true: NTC entre VCC e a saída).
 * @return Estrutura de parâmetros, por valor.
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * test_sensors.c: TEST_CASE do grupo `[logica]` (resistência, Beta, mV -> °C).
 */
static sensors_ntc_params_t params_teste(bool no_lado_alto) {
    const sensors_ntc_params_t p = {
        .vcc_mv = 3300.0f, .r_fixo_ohms = 10000.0f, .r0_ohms = 10000.0f,
        .t0_c = 25.0f, .beta = 3950.0f, .ntc_no_lado_alto = no_lado_alto, .offset_c = 0.0f,
    };
    return p;
}

/* ============================ FIXTURE ===================================== */

/**
 * @brief Fixture executada pelo Unity antes de cada TEST_CASE do app: parte de estado conhecido e inicializa o sensors.
 *
 * Ordem de montagem: (1) silencia o log de "sensors"; (2) `sensors_deinit`
 * defensivo (no primeiro teste emitiria um aviso de deinit sem init, daí o
 * silêncio); (3) restaura o log; (4) `sensors_init`, cuja falha aborta o app
 * (`ESP_ERROR_CHECK`).
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Estado de sensors.c (`s_inicializado`, handles do ADC) e o ADC1.
 *
 * @par Chamada por
 * Unity, antes de cada TEST_CASE (inclusive os de test_sensors_irq.c).
 */
void setUp(void) {
    esp_log_level_set("sensors", ESP_LOG_NONE);   /* deinit "defensivo" avisa no 1º teste */
    (void)sensors_deinit();
    esp_log_level_set("sensors", ESP_LOG_INFO);
    ESP_ERROR_CHECK(sensors_init());
}

/**
 * @brief Fixture executada pelo Unity após cada TEST_CASE do app: desfaz interrupções, fila e driver.
 *
 * Ordem de desmontagem: (1) `irq_teste_encerrar` (ISRs e fila de teste, se
 * criadas); (2) `sensors_deinit` com o log silenciado (o teste pode já ter
 * desinicializado o módulo); (3) restaura o log.
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Estado de sensors.c e de sensors_irq.c; `s_fila` (test_sensors_irq.c).
 *
 * @par Chamada por
 * Unity, após cada TEST_CASE (inclusive os de test_sensors_irq.c).
 */
void tearDown(void) {
    irq_teste_encerrar();                          /* ISRs e fila, se algum teste as criou */
    esp_log_level_set("sensors", ESP_LOG_NONE);
    (void)sensors_deinit();
    esp_log_level_set("sensors", ESP_LOG_INFO);
}

/**
 * @brief Silencia o log do módulo "sensors" nos testes que provocam avisos ou erros esperados.
 *
 * O nível é restaurado pela fixture (`setUp` e `tearDown`).
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nível de log da TAG "sensors" (configuração global do sistema de log).
 *
 * @par Chamada por
 * test_sensors.c: TEST_CASE do grupo `[hw]` que verificam caminhos de erro.
 */
static void silenciar_log(void) { esp_log_level_set("sensors", ESP_LOG_NONE); }

/* ============================================================================
 *  [logica] divisor de tensão -> resistência
 * ========================================================================== */

TEST_CASE("resistencia: NTC no lado alto com metade de VCC vale o resistor fixo", TAG_LOGICA) {
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 10000.0f, sensors_ntc_resistencia_ohms(1650.0f, &p));
}

TEST_CASE("resistencia: NTC no lado baixo com metade de VCC vale o resistor fixo", TAG_LOGICA) {
    const sensors_ntc_params_t p = params_teste(false);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 10000.0f, sensors_ntc_resistencia_ohms(1650.0f, &p));
}

TEST_CASE("resistencia: NTC no lado alto com 1100 mV vale 20 kohm", TAG_LOGICA) {
    /* Vout = Vcc/3 => Rf/(Rf+Rntc) = 1/3 => Rntc = 2*Rf. Conta feita à mão. */
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 20000.0f, sensors_ntc_resistencia_ohms(1100.0f, &p));
}

TEST_CASE("resistencia: NTC no lado baixo com 1100 mV vale 5 kohm", TAG_LOGICA) {
    /* Vout = Vcc/3 => Rntc/(Rf+Rntc) = 1/3 => Rntc = Rf/2. */
    const sensors_ntc_params_t p = params_teste(false);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 5000.0f, sensors_ntc_resistencia_ohms(1100.0f, &p));
}

TEST_CASE("resistencia: as duas topologias sao espelhadas em VCC - mV", TAG_LOGICA) {
    /* Propriedade: trocar a posição do NTC equivale a refletir a tensão. */
    const sensors_ntc_params_t alto  = params_teste(true);
    const sensors_ntc_params_t baixo = params_teste(false);
    TEST_ASSERT_FLOAT_WITHIN(0.5f,
        sensors_ntc_resistencia_ohms(800.0f, &alto),
        sensors_ntc_resistencia_ohms(3300.0f - 800.0f, &baixo));
}

TEST_CASE("resistencia: entradas invalidas devolvem NaN", TAG_LOGICA) {
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_ohms(0.0f, &p)));      /* curto */
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_ohms(-5.0f, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_ohms(3300.0f, &p)));   /* == VCC: aberto */
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_ohms(NAN, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_ohms(1650.0f, NULL)));
}

/* ============================================================================
 *  [logica] resistência -> °C (modelo Beta)
 * ========================================================================== */

TEST_CASE("celsius: R igual a R0 vale exatamente T0 (25 C)", TAG_LOGICA) {
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, sensors_ntc_resistencia_para_celsius(10000.0f, &p));
}

TEST_CASE("celsius: valor independente a 50 C (3588 ohm com Beta 3950)", TAG_LOGICA) {
    /* Valor calculado à parte, por exp(), e que bate com tabelas de NTC 10k B3950.
     * Evita o teste "circular" de conferir a fórmula com ela mesma. */
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 50.0f, sensors_ntc_resistencia_para_celsius(3588.0f, &p));
}

TEST_CASE("celsius: valor independente a 0 C (33620 ohm com Beta 3950)", TAG_LOGICA) {
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 0.0f, sensors_ntc_resistencia_para_celsius(33620.0f, &p));
}

TEST_CASE("celsius: mais resistencia significa mais frio (monotonia)", TAG_LOGICA) {
    const sensors_ntc_params_t p = params_teste(true);
    float anterior = sensors_ntc_resistencia_para_celsius(1000.0f, &p);
    for (float r = 1500.0f; r <= 100000.0f; r *= 1.5f) {
        const float t = sensors_ntc_resistencia_para_celsius(r, &p);
        TEST_ASSERT_TRUE_MESSAGE(t < anterior, "temperatura deveria cair quando R sobe");
        anterior = t;
    }
}

TEST_CASE("celsius: ida e volta (T -> R -> T) recupera a temperatura", TAG_LOGICA) {
    const sensors_ntc_params_t p = params_teste(true);
    const float temps[] = { -10.0f, 0.0f, 25.0f, 50.0f, 80.0f, 100.0f };
    for (unsigned i = 0; i < sizeof(temps) / sizeof(temps[0]); i++) {
        const float tk = temps[i] + 273.15f;
        const float r  = p.r0_ohms * expf(p.beta * (1.0f / tk - 1.0f / (p.t0_c + 273.15f)));
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, temps[i],
            sensors_ntc_resistencia_para_celsius(r, &p),
            "ida e volta falhou em um dos pontos");
    }
}

TEST_CASE("celsius: entradas invalidas devolvem NaN", TAG_LOGICA) {
    sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_para_celsius(0.0f, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_para_celsius(-1.0f, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_para_celsius(NAN, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_para_celsius(10000.0f, NULL)));
    p.beta = 0.0f;                                   /* evita divisão por zero */
    TEST_ASSERT_TRUE(isnan(sensors_ntc_resistencia_para_celsius(10000.0f, &p)));
}

/* ============================================================================
 *  [logica] mV -> °C completo
 * ========================================================================== */

TEST_CASE("mv_para_celsius: metade de VCC com R fixo = R0 vale 25 C", TAG_LOGICA) {
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, sensors_ntc_mv_para_celsius(1650.0f, &p));
}

TEST_CASE("mv_para_celsius: offset de calibracao e somado", TAG_LOGICA) {
    sensors_ntc_params_t p = params_teste(true);
    p.offset_c = 1.5f;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 26.5f, sensors_ntc_mv_para_celsius(1650.0f, &p));
}

TEST_CASE("mv_para_celsius: NTC no lado alto, mais mV significa mais quente", TAG_LOGICA) {
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_TRUE(sensors_ntc_mv_para_celsius(2000.0f, &p) > sensors_ntc_mv_para_celsius(1650.0f, &p));
    TEST_ASSERT_TRUE(sensors_ntc_mv_para_celsius(1650.0f, &p) > sensors_ntc_mv_para_celsius(1300.0f, &p));
}

TEST_CASE("mv_para_celsius: NTC no lado baixo, mais mV significa mais frio", TAG_LOGICA) {
    /* É esta inversão que o teste LAB "aquecer o sensor" usa para detectar
     * a topologia errada. */
    const sensors_ntc_params_t p = params_teste(false);
    TEST_ASSERT_TRUE(sensors_ntc_mv_para_celsius(2000.0f, &p) < sensors_ntc_mv_para_celsius(1650.0f, &p));
    TEST_ASSERT_TRUE(sensors_ntc_mv_para_celsius(1650.0f, &p) < sensors_ntc_mv_para_celsius(1300.0f, &p));
}

TEST_CASE("mv_para_celsius: tensao invalida devolve NaN", TAG_LOGICA) {
    const sensors_ntc_params_t p = params_teste(true);
    TEST_ASSERT_TRUE(isnan(sensors_ntc_mv_para_celsius(0.0f, &p)));
    TEST_ASSERT_TRUE(isnan(sensors_ntc_mv_para_celsius(3300.0f, &p)));
}

TEST_CASE("params_padrao reflete o menuconfig (inclusive a unidade do offset)", TAG_LOGICA) {
    const sensors_ntc_params_t p = sensors_ntc_params_padrao();
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)CONFIG_BIKE_NTC_VCC_MV, p.vcc_mv);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)CONFIG_BIKE_NTC_R_FIXO_OHMS, p.r_fixo_ohms);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)CONFIG_BIKE_NTC_R0_OHMS, p.r0_ohms);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, (float)CONFIG_BIKE_NTC_BETA, p.beta);
    /* O offset é configurado em DÉCIMOS de grau: verifica a conversão de unidade. */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, CONFIG_BIKE_NTC_OFFSET_DECI_C / 10.0f, p.offset_c);
    TEST_ASSERT_EQUAL(SENSORS_NTC_NO_LADO_ALTO, p.ntc_no_lado_alto);
}

/* ============================================================================
 *  [logica] polaridade e debounce
 * ========================================================================== */

TEST_CASE("nivel_para_ativo: ativo-alto", TAG_LOGICA) {
    TEST_ASSERT_TRUE(sensors_nivel_para_ativo(1, true));
    TEST_ASSERT_FALSE(sensors_nivel_para_ativo(0, true));
}

TEST_CASE("nivel_para_ativo: ativo-baixo", TAG_LOGICA) {
    TEST_ASSERT_FALSE(sensors_nivel_para_ativo(1, false));
    TEST_ASSERT_TRUE(sensors_nivel_para_ativo(0, false));
}

TEST_CASE("debounce: init define o valor estavel inicial", TAG_LOGICA) {
    sensors_debounce_t d;
    sensors_debounce_init(&d, true);
    TEST_ASSERT_TRUE(d.estavel);
    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, true, 3));
}

TEST_CASE("debounce: uma leitura divergente isolada nao muda o estado", TAG_LOGICA) {
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    TEST_ASSERT_FALSE(sensors_debounce_passo(&d, true, 3));
}

TEST_CASE("debounce: N leituras consecutivas confirmam a mudanca", TAG_LOGICA) {
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    TEST_ASSERT_FALSE(sensors_debounce_passo(&d, true, 3));   /* 1 */
    TEST_ASSERT_FALSE(sensors_debounce_passo(&d, true, 3));   /* 2 */
    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, true, 3));    /* 3: confirmou */
}

TEST_CASE("debounce: ruido alternado nunca muda o estado", TAG_LOGICA) {
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    for (int i = 0; i < 20; i++) {
        TEST_ASSERT_FALSE(sensors_debounce_passo(&d, (i % 2) == 0, 3));
    }
}

TEST_CASE("debounce: voltar ao valor estavel zera a contagem", TAG_LOGICA) {
    /* true,true,false,true,true com N=3 nunca confirma: o "false" no meio
     * reinicia a contagem. */
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    const bool seq[] = { true, true, false, true, true };
    bool saida = false;
    for (unsigned i = 0; i < sizeof(seq); i++) {
        saida = sensors_debounce_passo(&d, seq[i], 3);
    }
    TEST_ASSERT_FALSE(saida);
}

TEST_CASE("debounce: voltar tambem exige N leituras (simetria)", TAG_LOGICA) {
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    for (int i = 0; i < 3; i++) { (void)sensors_debounce_passo(&d, true, 3); }
    TEST_ASSERT_TRUE(d.estavel);

    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, false, 3));   /* 1 */
    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, false, 3));   /* 2 */
    TEST_ASSERT_FALSE(sensors_debounce_passo(&d, false, 3));  /* 3: voltou */
}

TEST_CASE("debounce: necessarias 1 ou 0 equivale a sem filtro", TAG_LOGICA) {
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, true, 1));
    sensors_debounce_init(&d, false);
    TEST_ASSERT_TRUE(sensors_debounce_passo(&d, true, 0));
}

TEST_CASE("debounce: ponteiro NULL nao quebra", TAG_LOGICA) {
    sensors_debounce_init(NULL, true);
    TEST_ASSERT_FALSE(sensors_debounce_passo(NULL, true, 3));
}

/* ============================================================================
 *  [hw] driver (não exige sensor ligado)
 * ========================================================================== */

TEST_CASE("init duplo retorna INVALID_STATE", TAG_HW) {
    silenciar_log();
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_init());
}

TEST_CASE("deinit seguido de init permite reinicializar (libera o ADC1)", TAG_HW) {
    ASSERT_ESP_OK(sensors_deinit());
    ASSERT_ESP_OK(sensors_init());    /* falharia com ESP_ERR_NOT_FOUND se o ADC1 não fosse liberado */
}

TEST_CASE("deinit sem init retorna INVALID_STATE", TAG_HW) {
    silenciar_log();
    ASSERT_ESP_OK(sensors_deinit());
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_deinit());
}

TEST_CASE("leituras antes do init retornam INVALID_STATE", TAG_HW) {
    silenciar_log();
    ASSERT_ESP_OK(sensors_deinit());
    bool b = false;
    float f = 0.0f;
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_inclinacao_ler_bruto(&b));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_ntc_ler_mv(&f));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_temperatura_ler(&f));
}

TEST_CASE("ponteiros NULL retornam INVALID_ARG", TAG_HW) {
    silenciar_log();
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_inclinacao_ler_bruto(NULL));
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_ntc_ler_mv(NULL));
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_temperatura_ler(NULL));
}

TEST_CASE("inclinacao lida bate com o nivel do pino e a polaridade", TAG_HW) {
    /* O sensor deve permanecer imóvel: se o pino mudar entre as duas
     * leituras, o teste pode falhar pelo movimento, e não pelo código. */
    bool inclinado = false;
    ASSERT_ESP_OK(sensors_inclinacao_ler_bruto(&inclinado));
    const bool esperado = sensors_nivel_para_ativo(gpio_get_level(SENS_PIN_INCLINACAO),
        SENSORS_INCLINACAO_ATIVO_ALTO);
    TEST_ASSERT_EQUAL(esperado, inclinado);
}

TEST_CASE("ntc_ler_mv devolve tensao dentro da faixa eletrica possivel", TAG_HW) {
    /* Sem sensor o pino flutua, mas a leitura deve ser ESP_OK e um valor
     * fisicamente possível (de 0 até VCC + 300 mV). */
    float mv = -1.0f;
    ASSERT_ESP_OK(sensors_ntc_ler_mv(&mv));
    TEST_ASSERT_TRUE(mv >= 0.0f);
    TEST_ASSERT_TRUE(mv <= (float)CONFIG_BIKE_NTC_VCC_MV + 300.0f);
}

TEST_CASE("temperatura_ler devolve OK plausivel ou INVALID_RESPONSE, nunca lixo", TAG_HW) {
    silenciar_log();
    float t = 0.0f;
    const esp_err_t err = sensors_temperatura_ler(&t);
    TEST_ASSERT_TRUE_MESSAGE(err == ESP_OK || err == ESP_ERR_INVALID_RESPONSE,
        "esperado OK ou INVALID_RESPONSE");
    if (err == ESP_OK) {
        TEST_ASSERT_TRUE(t >= SENSORS_TEMP_MIN_C && t <= SENSORS_TEMP_MAX_C);
    }
}

/* ============================================================================
 *  [lab] exigem sensores ligados e interação humana
 * ========================================================================== */

TEST_CASE("LAB: imprime mV, resistencia e temperatura (anote para calibrar)", TAG_LAB) {
    const sensors_ntc_params_t p = sensors_ntc_params_padrao();
    for (int i = 0; i < LAB_AMOSTRAS_PRINT; i++) {
        float mv = 0.0f;
        ASSERT_ESP_OK(sensors_ntc_ler_mv(&mv));
        ESP_LOGI("lab", "mV=%.0f  R_ntc=%.0f ohm  T=%.1f C", (double)mv,
            (double)sensors_ntc_resistencia_ohms(mv, &p),
            (double)sensors_ntc_mv_para_celsius(mv, &p));
        vTaskDelay(pdMS_TO_TICKS(LAB_PERIODO_MS));
    }
}

TEST_CASE("LAB: temperatura ambiente plausivel com o sensor ligado", TAG_LAB) {
    float t = 0.0f;
    ASSERT_ESP_OK(sensors_temperatura_ler(&t));
    TEST_ASSERT_TRUE_MESSAGE(t > LAB_TEMP_AMBIENTE_MIN && t < LAB_TEMP_AMBIENTE_MAX,
        "fora de 5..50 C: confira R_FIXO, R0, BETA, VCC e a fiacao (3V3, GND, S)");
}

TEST_CASE("LAB: aquecer o NTC com o dedo faz a temperatura subir", TAG_LAB) {
    float base = 0.0f;
    ASSERT_ESP_OK(sensors_temperatura_ler(&base));
    ESP_LOGW("lab", ">>> SEGURE o NTC entre os dedos por %d s <<<", LAB_JANELA_MS / 1000);

    float maximo = base;
    for (int ms = 0; ms < LAB_JANELA_MS; ms += LAB_PERIODO_MS) {
        float t = 0.0f;
        vTaskDelay(pdMS_TO_TICKS(LAB_PERIODO_MS));
        if (sensors_temperatura_ler(&t) == ESP_OK && t > maximo) { maximo = t; }
    }
    TEST_ASSERT_TRUE_MESSAGE(maximo > base + LAB_DELTA_AQUECER_C,
        "a temperatura nao subiu: se CAIU, inverta BIKE_NTC_NO_LADO_ALTO");
}

TEST_CASE("LAB: em repouso a inclinacao e estavel e false", TAG_LAB) {
    /* 10 leituras em 1 s (uma a cada LAB_PERIODO_TILT_MS): um pino
     * flutuando tende a oscilar, e o teste exige estabilidade além do valor. */
    for (int i = 0; i < 10; i++) {
        bool inclinado = true;
        ASSERT_ESP_OK(sensors_inclinacao_ler_bruto(&inclinado));
        TEST_ASSERT_FALSE_MESSAGE(inclinado,
            "veio true em repouso: inverta BIKE_INCLINACAO_ATIVO_ALTO ou confira a fiacao");
        vTaskDelay(pdMS_TO_TICKS(LAB_PERIODO_TILT_MS));
    }
}

TEST_CASE("LAB: inclinar o sensor e confirmado pelo debounce", TAG_LAB) {
    /* Usa o mesmo filtro da Task Inclinação: só passa se o valor
     * permanecer true por BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO leituras
     * seguidas. */
    ESP_LOGW("lab", ">>> INCLINE o KY-020 e MANTENHA dentro de %d s <<<", LAB_JANELA_MS / 1000);
    sensors_debounce_t d;
    sensors_debounce_init(&d, false);
    bool confirmado = false;
    for (int ms = 0; ms < LAB_JANELA_MS && !confirmado; ms += LAB_PERIODO_TILT_MS) {
        bool bruto = false;
        ASSERT_ESP_OK(sensors_inclinacao_ler_bruto(&bruto));
        confirmado = sensors_debounce_passo(&d, bruto, CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO);
        vTaskDelay(pdMS_TO_TICKS(LAB_PERIODO_TILT_MS));
    }
    TEST_ASSERT_TRUE_MESSAGE(confirmado, "inclinacao nao confirmada: confira a fiacao e o GPIO");
}

TEST_CASE("LAB: inclinar o sensor muda a leitura para true", TAG_LAB) {
    ESP_LOGW("lab", ">>> INCLINE o KY-020 dentro de %d s <<<", LAB_JANELA_MS / 1000);
    bool visto = false;
    for (int ms = 0; ms < LAB_JANELA_MS && !visto; ms += LAB_PERIODO_TILT_MS) {
        bool inclinado = false;
        ASSERT_ESP_OK(sensors_inclinacao_ler_bruto(&inclinado));
        visto = inclinado;
        vTaskDelay(pdMS_TO_TICKS(LAB_PERIODO_TILT_MS));
    }
    TEST_ASSERT_TRUE_MESSAGE(visto, "nao detectou inclinacao: confira a fiacao e o GPIO");
}

/* ============================================================================
 *  [logica] janela de tensão válida do ADC
 * ========================================================================== */

TEST_CASE("adc_mv_valido: abaixo do minimo e invalido", TAG_LOGICA) {
    TEST_ASSERT_FALSE(sensors_adc_mv_valido(SENS_ADC_MV_MIN_VALIDO - 1.0f));
}

TEST_CASE("adc_mv_valido: no minimo exato e valido", TAG_LOGICA) {
    TEST_ASSERT_TRUE(sensors_adc_mv_valido(SENS_ADC_MV_MIN_VALIDO));
}

TEST_CASE("adc_mv_valido: no maximo exato e valido", TAG_LOGICA) {
    TEST_ASSERT_TRUE(sensors_adc_mv_valido(SENS_ADC_MV_MAX_VALIDO));
}

TEST_CASE("adc_mv_valido: acima do maximo e invalido", TAG_LOGICA) {
    TEST_ASSERT_FALSE(sensors_adc_mv_valido(SENS_ADC_MV_MAX_VALIDO + 1.0f));
}

TEST_CASE("adc_mv_valido: NaN e invalido", TAG_LOGICA) {
    TEST_ASSERT_FALSE(sensors_adc_mv_valido(NAN));
}

TEST_CASE("adc_mv_valido: REGRESSAO 142 mV (pino aberto medido) e invalido", TAG_LOGICA) {
#ifdef CONFIG_BIKE_TEMP_SENSOR_LM35
    TEST_IGNORE_MESSAGE("regressao especifica do NTC");
#else
    TEST_ASSERT_FALSE(sensors_adc_mv_valido(142.0f));
#endif
}

/* ============================================================================
 *  [logica] conversão do LM35
 * ========================================================================== */

TEST_CASE("lm35: 250 mV valem 25 C", TAG_LOGICA) {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 25.0f, sensors_lm35_mv_para_celsius(250.0f, 0.0f));
}

TEST_CASE("lm35: 1000 mV valem 100 C", TAG_LOGICA) {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, sensors_lm35_mv_para_celsius(1000.0f, 0.0f));
}

TEST_CASE("lm35: o offset de calibracao e somado", TAG_LOGICA) {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 23.5f, sensors_lm35_mv_para_celsius(250.0f, -1.5f));
}

TEST_CASE("lm35: tensao negativa, NaN e infinito devolvem NaN", TAG_LOGICA) {
    TEST_ASSERT_TRUE(isnan(sensors_lm35_mv_para_celsius(-1.0f, 0.0f)));
    TEST_ASSERT_TRUE(isnan(sensors_lm35_mv_para_celsius(NAN, 0.0f)));
    TEST_ASSERT_TRUE(isnan(sensors_lm35_mv_para_celsius(INFINITY, 0.0f)));
}

/*
 * ============================================================================
 *  COMPORTAMENTO ESPERADO EM EXECUÇÃO
 * ============================================================================
 *  1. Recomenda-se executar por grupo: [logica] (nenhum efeito físico), depois
 *     [hw] e, por fim, [lab] com os sensores conectados. Não se recomenda
 *     "*": os testes [lab] falham sem os sensores.
 *  2. Resultado esperado deste arquivo: 38 testes [logica] e 8 testes [hw]
 *     sem falhas (no modo LM35, o teste de regressão de 142 mV é ignorado).
 *  3. No teste [lab] "imprime", com o sensor em repouso a cerca de 25 °C e
 *     resistor fixo = R0 = 10 kΩ: tensão próxima de 1650 mV e temperatura
 *     próxima à do ambiente. Valores diferentes indicam a necessidade de
 *     ajustar o menuconfig (R_FIXO, R0, BETA, VCC) e repetir o teste.
 *  4. O teste [lab] "aquecer" detecta a topologia invertida: falha com a
 *     mensagem "CAIU" indica que BIKE_NTC_NO_LADO_ALTO deve ser invertida.
 *  5. ESP_ERR_INVALID_RESPONSE com o sensor conectado: tensão próxima de
 *     0 mV indica fio solto no GND ou curto; próxima de 3100 mV ou acima,
 *     pino aberto ou ADC saturado.
 *
 * ============================================================================
 *  RESTRIÇÕES E CUIDADOS DE USO
 * ============================================================================
 *  1. O módulo NTC deve ser alimentado com 3,3 V: com 5 V, o sinal pode
 *     ultrapassar 3,3 V e danificar o pino do ESP32.
 *  2. Pinos do ADC2 não funcionam com o Wi-Fi ativo; `sensors_init` recusa
 *     esses pinos.
 *  3. Uma temperatura calculada a partir de um pino solto não é confiável;
 *     por isso existem a janela de tensão válida e o
 *     ESP_ERR_INVALID_RESPONSE.
 *  4. Comparações de float com NaN por <, > ou == são sempre falsas; usam-se
 *     isnan() e a forma negada "!(x > 0)".
 *  5. O Kconfig não possui tipo real: o offset é configurado em décimos de
 *     grau e dividido por 10.0f (verificado pelo teste "params_padrao...").
 *  6. O filtro anti-ressalto opera por contagem de amostras, sem espera
 *     bloqueante, para não travar a task.
 *  7. `adc_oneshot_read` não pode ser chamada de ISR (usa *mutex*).
 *  8. No teste [hw] de inclinação, o sensor em movimento produz leituras
 *     discordantes por causa do movimento, e não do código.
 * ============================================================================
 */
