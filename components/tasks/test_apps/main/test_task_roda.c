/*
 * ============================================================================
 *  test_task_roda.c  -  Testes da Task Roda (task_roda.c)
 * ============================================================================
 *
 *  OBJETIVO DO GRUPO
 *    Verificar as funções puras de cálculo da velocidade
 *    (`roda_velocidade_kmh`), da janela móvel (`roda_janela_*`) e de
 *    plausibilidade (`roda_velocidade_plausivel`, `roda_intervalo_valido`), o
 *    ciclo de vida da task e, com pulsos reais gerados no pino do Hall, a
 *    publicação no bike_state, a produção de amostras para a Telemetria, o
 *    período fixo sem deriva (*drift*), a contagem de atrasos e descartes, a
 *    rejeição de leituras implausíveis e a margem de pilha.
 *    Estrutura Arrange-Act-Assert.
 *
 *  TAGS
 *    `[task_roda][logica]` (macro `TAG_LOGICA`): funções puras.
 *    `[task_roda][hw]` (macro `TAG_HW`): ciclo de vida (start/stop, stats,
 *        pilha).
 *    `[task_roda][integ]` (macro `TAG_INTEG`): integração com laço de
 *        retorno (*loopback*) no pino do Hall: o próprio teste gera os
 *        pulsos.
 *
 *  PRECONDIÇÕES DE HARDWARE
 *    - `[logica]`: apenas a placa ESP32.
 *    - `[hw]` e `[integ]`: desconectar os módulos dos GPIO 25, 26, 27 e 33
 *      (valores padrão do menuconfig), colocados em laço de retorno pela
 *      fixture.
 *    Os testes `[logica]` usam parâmetros literais (roda de 2100 mm, 1 ímã).
 *    Os espaçamentos dos testes `[integ]` (`ESPACO_LENTO_TICKS`,
 *    `ESPACO_RAPIDO_TICKS`) pressupõem os padrões do Kconfig
 *    (CONFIG_BIKE_RODA_CIRCUNFERENCIA_MM = 2100, CONFIG_BIKE_RODA_PULSOS_POR_VOLTA
 *    = 1); com outros valores, a plausibilidade dessas velocidades muda e os
 *    espaçamentos devem ser ajustados.
 *
 *  FIXTURE
 *    `setUp` e `tearDown` estão em test_fixture.c (filas, bike_state a
 *    20 km/h, actuators, sensors, sensors_irq e pinos em repouso). Cada teste
 *    inicia a Task Roda com `iniciar_roda`; alguns substituem
 *    `g_q_telemetria` por uma fila de tamanho próprio antes do início.
 *
 *  O QUE CADA TEST_CASE VERIFICA (34 casos: 14 `[logica]`, 9 `[hw]`, 11 `[integ]`)
 *    [logica] velocidade
 *      "velocidade: 1 pulso em 500 ms com roda de 2100 mm vale 15,12 km/h"
 *      "velocidade: zero pulsos vale zero"
 *      "velocidade: dobrar os pulsos dobra a velocidade"
 *      "velocidade: dobrar o intervalo divide por dois"
 *      "velocidade: dois imas por volta dividem a velocidade por dois"
 *      "velocidade: parametros invalidos devolvem NaN"  intervalo, roda e ímãs nulos.
 *    [logica] janela móvel
 *      "janela: vazia vale zero"
 *      "janela: soma pulsos e intervalos (1 pulso em 1000 ms = 7,56 km/h)"
 *      "janela: cheia descarta a amostra mais antiga"
 *      "janela: tamanho e limitado a 1..RODA_JANELA_MAX"
 *      "janela: amostra com intervalo zero e ignorada"
 *      "janela: ponteiro NULL nao quebra"
 *    [logica] plausibilidade e intervalo
 *      "plausivel: limites 0 e maximo sao validos, acima e invalido"  0 a 80 km/h; NaN inválido.
 *      "intervalo_valido: aceita a partir de 50% do periodo"
 *    [hw] ciclo de vida
 *      "start com cfg NULL retorna INVALID_ARG"
 *      "start com fila NULL retorna INVALID_ARG"
 *      "start com periodo abaixo do minimo retorna INVALID_ARG"
 *      "start com periodo nao multiplo do tick retorna INVALID_ARG"  255 ms.
 *      "start duplo retorna INVALID_STATE"
 *      "stop sem start retorna INVALID_STATE"
 *      "start, stop e start de novo funcionam"
 *      "stats com ponteiro NULL retorna INVALID_ARG"
 *      "pilha livre vale 0 quando a task nao existe"
 *    [integ] laço de retorno no Hall
 *      "sem pulsos a velocidade no bike_state fica em zero"
 *      "N pulsos do Hall aparecem em pulsos_total"
 *      "pulsos recentes produzem velocidade maior que zero"
 *      "sem novos pulsos a velocidade volta a zero depois da janela"
 *      "telemetria: uma amostra por ciclo, no periodo configurado"  desvio < 25 ms.
 *      "telemetria: pulsos_total da ultima amostra bate com os pulsos gerados"
 *      "o periodo NAO acumula drift mesmo com ciclo que trabalha 30 ms"  erro < 20 ms.
 *      "ciclo mais longo que o periodo: conta atrasos e a task continua"
 *      "fila de telemetria cheia: descarta, conta e a task continua"
 *      "rajada de pulsos implausivel e descartada"  cerca de 150 km/h.
 *      "a pilha da task tem sobra depois de varios ciclos"  >= 256 bytes.
 *
 *  Comportamento esperado em execução e restrições de uso: final do arquivo.
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "unity.h"

#include "bike_state.h"
#include "task_roda.h"
#include "tasks_amostras.h"
#include "tasks_config.h"
#include "test_fixture.h"

/* Etiquetas do menu do Unity: permitem executar cada grupo separadamente. */
#define TAG_LOGICA  "[task_roda][logica]"
#define TAG_HW      "[task_roda][hw]"
#define TAG_INTEG   "[task_roda][integ]"

/*
 * ASSERT_ESP: compara um `esp_err_t` com o esperado e, em falha, imprime o
 * nome do erro obtido (`esp_err_to_name`). ASSERT_ESP_OK: atalho para ESP_OK.
 */
#define ASSERT_ESP(esperado, expressao)                                        \
    do {                                                                       \
        esp_err_t err_assert_ = (expressao);                                   \
        TEST_ASSERT_EQUAL_MESSAGE((esperado), err_assert_,                     \
                                  esp_err_to_name(err_assert_));               \
    } while (0)
#define ASSERT_ESP_OK(expressao)  ASSERT_ESP(ESP_OK, (expressao))

/* Pino do Hall e níveis: ocioso e "outro" (o nível que, ao voltar ao
 * ocioso, completa a borda contada), conforme CONFIG_BIKE_HALL_BORDA_DESCIDA. */
#define PIN_HALL   ((gpio_num_t)CONFIG_BIKE_GPIO_HALL)
#ifdef CONFIG_BIKE_HALL_BORDA_DESCIDA
#define NIVEL_HALL_OCIOSO   1
#define NIVEL_HALL_OUTRO    0
#else
#define NIVEL_HALL_OCIOSO   0
#define NIVEL_HALL_OUTRO    1
#endif

/* ---------------------------------------------------------------------------
 * Constantes de teste (velocidades calculadas para roda de 2100 mm e 1 ímã).
 *   PERIODO_TESTE_MS      : 200 ms; 1 pulso a cada 200 ms equivale a 37,8 km/h.
 *   PERIODO_RAPIDO_MS     : 100 ms, nos testes de temporização.
 *   N_PULSOS              : 3 pulsos gerados nos testes de contagem.
 *   ESPACO_LENTO_TICKS    : 30 ticks (300 ms) entre pulsos: velocidade plausível.
 *   ESPACO_RAPIDO_TICKS   : 3 ticks; com PULSO_ALTO_TICKS, 1 pulso a cada
 *                           cerca de 50 ms (cerca de 150 km/h): implausível.
 *   PULSOS_RAJADA         : 10 pulsos na rajada implausível.
 *   PULSO_ALTO_TICKS      : 2 ticks (20 ms) no nível "outro", acima da janela
 *                           anti-ressalto padrão do Hall (10 ms).
 *   GANCHO_NORMAL_MS      : 30 ms de trabalho simulado por ciclo.
 *   GANCHO_LENTO_MS       : 150 ms de trabalho, acima do período de 100 ms.
 *   CICLOS_DRIFT          : 11 ciclos no teste de deriva (10 intervalos).
 *   CICLOS_ATRASO         : 6 ciclos no teste de atraso.
 *   DRIFT_TOLERANCIA_US   : 20 000 us (2 ticks), incerteza da primeira e da
 *                           última leitura.
 *   JITTER_AMOSTRAS_US    : 25 000 us, variação aceita entre amostras.
 *   ESPERA_CICLOS_TETO_MS : 4000 ms, teto de espera por ciclos.
 *   STACK_MARGEM_MIN_BYTES: 256 bytes, sobra mínima de pilha exigida.
 *   FILA_PEQUENA          : 1 posição, no teste de fila cheia.
 *   FILA_GRANDE           : 16 posições, para que nenhuma amostra se perca.
 *   VELOCIDADE_SUJA_KMH   : 15 km/h, valor prévio que a task deve sobrescrever.
 * ------------------------------------------------------------------------- */
#define PERIODO_TESTE_MS     200     /* 1 pulso/200 ms = 37,8 km/h: plausível */
#define PERIODO_RAPIDO_MS    100     /* testes de temporização             */
#define N_PULSOS             3
#define ESPACO_LENTO_TICKS   30      /* 300 ms entre pulsos: plausível     */
#define ESPACO_RAPIDO_TICKS  3       /* pulsos a cada ~50 ms: implausível  */
#define PULSOS_RAJADA        10
#define PULSO_ALTO_TICKS     2       /* tempo no nível "outro" (> janela de 10 ms) */
#define GANCHO_NORMAL_MS     30      /* ciclo com 30 ms de trabalho         */
#define GANCHO_LENTO_MS      150     /* ciclo MAIOR que o período (100 ms)  */
#define CICLOS_DRIFT         11
#define CICLOS_ATRASO        6
#define DRIFT_TOLERANCIA_US  20000   /* 2 ticks: incerteza da 1ª e da última leitura */
#define JITTER_AMOSTRAS_US   25000   /* variação aceita entre amostras     */
#define ESPERA_CICLOS_TETO_MS 4000
#define STACK_MARGEM_MIN_BYTES 256U
#define FILA_PEQUENA         1U
#define FILA_GRANDE          16U
#define VELOCIDADE_SUJA_KMH  15.0f

/**
 * @brief Ganchos de ciclo: simulam trabalho de 30 ms (`hook_trabalho_normal`)
 *        ou de 150 ms, maior que o período (`hook_trabalho_lento`).
 *
 * @par Contexto de execução
 * Task Roda (chamados a cada ciclo por meio de `gancho_ciclo`). Bloqueantes
 * por `GANCHO_NORMAL_MS` ou `GANCHO_LENTO_MS`, com `vTaskDelay`.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * Task Roda, quando iniciada pelos testes de deriva e de atraso.
 */
static void hook_trabalho_normal(void) { vTaskDelay(MS_PARA_TICKS_CEIL(GANCHO_NORMAL_MS)); }
static void hook_trabalho_lento(void)  { vTaskDelay(MS_PARA_TICKS_CEIL(GANCHO_LENTO_MS)); }

/**
 * @brief Inicia a Task Roda com a fila de telemetria da fixture e exige ESP_OK.
 *
 * @param periodo_ms Período do ciclo, em ms (0 usa RODA_PERIODO_MS).
 * @param gancho     Gancho chamado a cada ciclo, ou NULL.
 *
 * @par Contexto de execução
 * Task do Unity. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - fila `g_q_telemetria`: produzida pela task; o teste pode consumi-la.
 *
 * @par Chamada por
 * Testes `[hw]` e `[integ]` deste arquivo.
 */
static void iniciar_roda(uint32_t periodo_ms, void (*gancho)(void)) {
    const task_roda_cfg_t c = {
        .fila_telemetria = g_q_telemetria, .periodo_ms = periodo_ms, .gancho_ciclo = gancho,
    };
    ASSERT_ESP_OK(task_roda_start(&c));
}

/**
 * @brief Gera um pulso do ímã no pino do Hall (ocioso -> outro -> ocioso)
 *        seguido de um intervalo.
 *
 * @param espaco_ticks Intervalo após o pulso, em *ticks*.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante por `PULSO_ALTO_TICKS + espaco_ticks`.
 *
 * @par Recursos compartilhados
 * - pino `PIN_HALL` (GPIO): a borda dispara a ISR do Hall, que incrementa o
 *   contador protegido por `portMUX` em sensors_irq.c.
 *
 * @par Chamada por
 * Testes `[integ]` deste arquivo.
 */
static void pulso_hall(int espaco_ticks) {
    ESP_ERROR_CHECK(gpio_set_level(PIN_HALL, NIVEL_HALL_OUTRO));
    vTaskDelay(PULSO_ALTO_TICKS);
    ESP_ERROR_CHECK(gpio_set_level(PIN_HALL, NIVEL_HALL_OCIOSO));
    vTaskDelay(espaco_ticks);
}

/**
 * @brief Aguarda n períodos mais meio período, com bloqueio (sem *busy-wait*).
 *
 * @param n          Número de períodos.
 * @param periodo_ms Período da task, em ms.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante por `n * periodo_ms + periodo_ms / 2` ms.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * Testes `[integ]` deste arquivo.
 */
static void esperar_ciclos_do_periodo(unsigned n, uint32_t periodo_ms) {
    vTaskDelay(pdMS_TO_TICKS(n * periodo_ms + periodo_ms / 2U));   /* bloqueia, sem busy-wait */
}

/**
 * @brief Aguarda, em passos de 20 ms, até a task completar n ciclos.
 *
 * @param n       Número mínimo de ciclos (`stats.ciclos`).
 * @param teto_ms Tempo máximo de espera, em ms.
 * @return true se os ciclos foram atingidos dentro do prazo.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante por até `teto_ms`.
 *
 * @par Recursos compartilhados
 * - estatísticas da Task Roda (`portMUX` interno): lidas por
 *   `task_roda_stats_obter`.
 *
 * @par Chamada por
 * Testes `[integ]` deste arquivo.
 */
static bool esperar_ate_ciclos(uint32_t n, int teto_ms) {
    for (int t = 0; t < teto_ms; t += 20) {
        task_roda_stats_t st;
        ESP_ERROR_CHECK(task_roda_stats_obter(&st));
        if (st.ciclos >= n) { return true; }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return false;
}

/* ============================================================================
 *  [logica] velocidade
 * ========================================================================== */

TEST_CASE("velocidade: 1 pulso em 500 ms com roda de 2100 mm vale 15,12 km/h", TAG_LOGICA) {
    /* 2100 mm/500 ms = 4,2 m/s; vezes 3,6 = 15,12 km/h (valor calculado à parte). */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.12f, roda_velocidade_kmh(1, 500, 2100.0f, 1.0f));
}

TEST_CASE("velocidade: zero pulsos vale zero", TAG_LOGICA) {
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, roda_velocidade_kmh(0, 500, 2100.0f, 1.0f));
}

TEST_CASE("velocidade: dobrar os pulsos dobra a velocidade", TAG_LOGICA) {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 30.24f, roda_velocidade_kmh(2, 500, 2100.0f, 1.0f));
}

TEST_CASE("velocidade: dobrar o intervalo divide por dois", TAG_LOGICA) {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.56f, roda_velocidade_kmh(1, 1000, 2100.0f, 1.0f));
}

TEST_CASE("velocidade: dois imas por volta dividem a velocidade por dois", TAG_LOGICA) {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.56f, roda_velocidade_kmh(1, 500, 2100.0f, 2.0f));
}

TEST_CASE("velocidade: parametros invalidos devolvem NaN", TAG_LOGICA) {
    TEST_ASSERT_TRUE(isnan(roda_velocidade_kmh(1, 0, 2100.0f, 1.0f)));      /* intervalo 0 */
    TEST_ASSERT_TRUE(isnan(roda_velocidade_kmh(1, 500, 0.0f, 1.0f)));       /* roda 0      */
    TEST_ASSERT_TRUE(isnan(roda_velocidade_kmh(1, 500, 2100.0f, 0.0f)));    /* 0 imas      */
}

/* ============================================================================
 *  [logica] janela móvel
 * ========================================================================== */

TEST_CASE("janela: vazia vale zero", TAG_LOGICA) {
    roda_janela_t j;
    roda_janela_init(&j, 4);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, roda_janela_velocidade_kmh(&j, 2100.0f, 1.0f));
}

TEST_CASE("janela: soma pulsos e intervalos (1 pulso em 1000 ms = 7,56 km/h)", TAG_LOGICA) {
    roda_janela_t j;
    roda_janela_init(&j, 4);
    roda_janela_adicionar(&j, 1, 500);
    roda_janela_adicionar(&j, 0, 500);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.56f, roda_janela_velocidade_kmh(&j, 2100.0f, 1.0f));
}

TEST_CASE("janela: cheia descarta a amostra mais antiga", TAG_LOGICA) {
    roda_janela_t j;
    roda_janela_init(&j, 2);
    roda_janela_adicionar(&j, 9, 500);   /* sai da janela */
    roda_janela_adicionar(&j, 1, 500);
    roda_janela_adicionar(&j, 1, 500);
    /* Apenas as duas últimas contam: 2 pulsos em 1000 ms = 15,12 km/h. */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.12f, roda_janela_velocidade_kmh(&j, 2100.0f, 1.0f));
}

TEST_CASE("janela: tamanho e limitado a 1..RODA_JANELA_MAX", TAG_LOGICA) {
    roda_janela_t j;
    roda_janela_init(&j, 0);
    TEST_ASSERT_EQUAL_UINT8(1, j.tamanho);
    roda_janela_init(&j, 200);
    TEST_ASSERT_EQUAL_UINT8(RODA_JANELA_MAX, j.tamanho);
}

TEST_CASE("janela: amostra com intervalo zero e ignorada", TAG_LOGICA) {
    roda_janela_t j;
    roda_janela_init(&j, 4);
    roda_janela_adicionar(&j, 5, 0);
    TEST_ASSERT_EQUAL_UINT8(0, j.preenchidas);
}

TEST_CASE("janela: ponteiro NULL nao quebra", TAG_LOGICA) {
    roda_janela_init(NULL, 4);
    roda_janela_adicionar(NULL, 1, 500);
    TEST_ASSERT_TRUE(isnan(roda_janela_velocidade_kmh(NULL, 2100.0f, 1.0f)));
}

/* ============================================================================
 *  [logica] plausibilidade e intervalo
 * ========================================================================== */

TEST_CASE("plausivel: limites 0 e maximo sao validos, acima e invalido", TAG_LOGICA) {
    TEST_ASSERT_TRUE(roda_velocidade_plausivel(0.0f));
    TEST_ASSERT_TRUE(roda_velocidade_plausivel(VELOCIDADE_MAX_PLAUSIVEL_KMH));
    TEST_ASSERT_FALSE(roda_velocidade_plausivel(VELOCIDADE_MAX_PLAUSIVEL_KMH + 0.1f));
    TEST_ASSERT_FALSE(roda_velocidade_plausivel(-0.1f));
    TEST_ASSERT_FALSE(roda_velocidade_plausivel(NAN));
}

TEST_CASE("intervalo_valido: aceita a partir de 50% do periodo", TAG_LOGICA) {
    TEST_ASSERT_TRUE(roda_intervalo_valido(250000, 500));     /* exatamente 50 % */
    TEST_ASSERT_FALSE(roda_intervalo_valido(249999, 500));
    TEST_ASSERT_TRUE(roda_intervalo_valido(500000, 500));
}

/* ============================================================================
 *  [hw] ciclo de vida
 * ========================================================================== */

TEST_CASE("start com cfg NULL retorna INVALID_ARG", TAG_HW) {
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_roda_start(NULL));
}

TEST_CASE("start com fila NULL retorna INVALID_ARG", TAG_HW) {
    const task_roda_cfg_t c = { .fila_telemetria = NULL, .periodo_ms = 0, .gancho_ciclo = NULL };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_roda_start(&c));
}

TEST_CASE("start com periodo abaixo do minimo retorna INVALID_ARG", TAG_HW) {
    const task_roda_cfg_t c = { .fila_telemetria = g_q_telemetria,
                                .periodo_ms = RODA_PERIODO_MIN_MS - portTICK_PERIOD_MS };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_roda_start(&c));
}

TEST_CASE("start com periodo nao multiplo do tick retorna INVALID_ARG", TAG_HW) {
    const task_roda_cfg_t c = { .fila_telemetria = g_q_telemetria,
                                .periodo_ms = 255 };   /* 255 % 10 != 0 com tick de 10 ms */
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_roda_start(&c));
}

TEST_CASE("start duplo retorna INVALID_STATE", TAG_HW) {
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    fixture_silenciar_modulos(ESP_LOG_NONE);
    const task_roda_cfg_t c = { .fila_telemetria = g_q_telemetria, .periodo_ms = PERIODO_TESTE_MS };
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_roda_start(&c));
}

TEST_CASE("stop sem start retorna INVALID_STATE", TAG_HW) {
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_roda_stop());
}

TEST_CASE("start, stop e start de novo funcionam", TAG_HW) {
    iniciar_roda(PERIODO_RAPIDO_MS, NULL);
    ASSERT_ESP_OK(task_roda_stop());
    iniciar_roda(PERIODO_RAPIDO_MS, NULL);
}

TEST_CASE("stats com ponteiro NULL retorna INVALID_ARG", TAG_HW) {
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_roda_stats_obter(NULL));
}

TEST_CASE("pilha livre vale 0 quando a task nao existe", TAG_HW) {
    TEST_ASSERT_EQUAL_UINT32(0, task_roda_stack_livre_bytes());
}

/* ============================================================================
 *  [integ] comportamento (loopback no Hall)
 * ========================================================================== */

TEST_CASE("sem pulsos a velocidade no bike_state fica em zero", TAG_INTEG) {
    ASSERT_ESP_OK(bike_state_set_velocidade(VELOCIDADE_SUJA_KMH, 0));   /* a task deve sobrescrever */
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    esperar_ciclos_do_periodo(2, PERIODO_TESTE_MS);

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, s.velocidade_kmh);
    TEST_ASSERT_EQUAL_UINT32(0, s.pulsos_total);
}

TEST_CASE("N pulsos do Hall aparecem em pulsos_total", TAG_INTEG) {
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    for (int i = 0; i < N_PULSOS; i++) { pulso_hall(ESPACO_LENTO_TICKS); }
    esperar_ciclos_do_periodo(2, PERIODO_TESTE_MS);

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_EQUAL_UINT32(N_PULSOS, s.pulsos_total);
}

TEST_CASE("pulsos recentes produzem velocidade maior que zero", TAG_INTEG) {
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    for (int i = 0; i < N_PULSOS; i++) { pulso_hall(ESPACO_LENTO_TICKS); }
    esperar_ciclos_do_periodo(1, PERIODO_TESTE_MS);   /* o último pulso ainda está na janela */

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.velocidade_kmh > 0.0f);
    TEST_ASSERT_TRUE(s.velocidade_kmh <= VELOCIDADE_MAX_PLAUSIVEL_KMH);
}

TEST_CASE("sem novos pulsos a velocidade volta a zero depois da janela", TAG_INTEG) {
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    for (int i = 0; i < N_PULSOS; i++) { pulso_hall(ESPACO_LENTO_TICKS); }

    /* Janela de N amostras: após N + 3 períodos sem pulso, restam apenas zeros. */
    esperar_ciclos_do_periodo(CONFIG_BIKE_RODA_JANELA_AMOSTRAS + 3, PERIODO_TESTE_MS);
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, s.velocidade_kmh);
}

TEST_CASE("telemetria: uma amostra por ciclo, no periodo configurado", TAG_INTEG) {
    iniciar_roda(PERIODO_RAPIDO_MS, NULL);

    amostra_roda_t a1, a2, a3;
    TEST_ASSERT_TRUE(xQueueReceive(g_q_telemetria, &a1, pdMS_TO_TICKS(500)) == pdTRUE);
    TEST_ASSERT_TRUE(xQueueReceive(g_q_telemetria, &a2, pdMS_TO_TICKS(500)) == pdTRUE);
    TEST_ASSERT_TRUE(xQueueReceive(g_q_telemetria, &a3, pdMS_TO_TICKS(500)) == pdTRUE);

    const int64_t esperado_us = (int64_t)PERIODO_RAPIDO_MS * 1000;
    int64_t d1 = (a2.t_us - a1.t_us) - esperado_us;
    int64_t d2 = (a3.t_us - a2.t_us) - esperado_us;
    if (d1 < 0) { d1 = -d1; }
    if (d2 < 0) { d2 = -d2; }
    TEST_ASSERT_TRUE_MESSAGE(d1 < JITTER_AMOSTRAS_US && d2 < JITTER_AMOSTRAS_US, "periodo entre amostras fora do esperado");
}

TEST_CASE("telemetria: pulsos_total da ultima amostra bate com os pulsos gerados", TAG_INTEG) {
    vQueueDelete(g_q_telemetria);                       /* fila grande: nada é descartado */
    g_q_telemetria = xQueueCreate(FILA_GRANDE, AMOSTRA_RODA_ITEM_SIZE);
    TEST_ASSERT_NOT_NULL(g_q_telemetria);
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    iniciar_roda(PERIODO_TESTE_MS, NULL);

    for (int i = 0; i < N_PULSOS; i++) { pulso_hall(ESPACO_LENTO_TICKS); }
    esperar_ciclos_do_periodo(2, PERIODO_TESTE_MS);

    amostra_roda_t a, ultima = {0};
    uint32_t anterior = 0;
    while (xQueueReceive(g_q_telemetria, &a, 0) == pdTRUE) {
        TEST_ASSERT_TRUE_MESSAGE(a.pulsos_total >= anterior, "pulsos_total nao pode diminuir");
        anterior = a.pulsos_total;
        ultima = a;
    }
    TEST_ASSERT_EQUAL_UINT32(N_PULSOS, ultima.pulsos_total);
}

TEST_CASE("o periodo NAO acumula drift mesmo com ciclo que trabalha 30 ms", TAG_INTEG) {
    iniciar_roda(PERIODO_RAPIDO_MS, hook_trabalho_normal);
    TEST_ASSERT_TRUE_MESSAGE(esperar_ate_ciclos(CICLOS_DRIFT, ESPERA_CICLOS_TETO_MS), "task nao completou os ciclos");

    task_roda_stats_t st;
    ASSERT_ESP_OK(task_roda_stats_obter(&st));
    const int64_t total_us    = st.t_ultimo_us - st.t_primeiro_us;
    const int64_t esperado_us = (int64_t)(st.ciclos - 1U) * PERIODO_RAPIDO_MS * 1000;
    int64_t erro_us = total_us - esperado_us;
    if (erro_us < 0) { erro_us = -erro_us; }

    /* Com vTaskDelay(100) em vez de xTaskDelayUntil, o erro seria de cerca
     * de 30 ms por ciclo: após 10 ciclos, cerca de 300 ms (15 vezes a
     * tolerância). */
    TEST_ASSERT_TRUE_MESSAGE(erro_us < DRIFT_TOLERANCIA_US, "drift acumulado: o periodo nao esta fixo");
}

TEST_CASE("ciclo mais longo que o periodo: conta atrasos e a task continua", TAG_INTEG) {
    fixture_silenciar_modulos(ESP_LOG_ERROR);
    iniciar_roda(PERIODO_RAPIDO_MS, hook_trabalho_lento);
    TEST_ASSERT_TRUE(esperar_ate_ciclos(CICLOS_ATRASO, ESPERA_CICLOS_TETO_MS));

    task_roda_stats_t st;
    ASSERT_ESP_OK(task_roda_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.ciclos_atrasados >= 3, "xTaskDelayUntil deveria ter acusado atraso");
    ASSERT_ESP_OK(task_roda_stop());     /* a task ainda responde: não travou */
}

TEST_CASE("fila de telemetria cheia: descarta, conta e a task continua", TAG_INTEG) {
    vQueueDelete(g_q_telemetria);
    g_q_telemetria = xQueueCreate(FILA_PEQUENA, AMOSTRA_RODA_ITEM_SIZE);   /* nenhuma task esvazia */
    TEST_ASSERT_NOT_NULL(g_q_telemetria);
    iniciar_roda(PERIODO_RAPIDO_MS, NULL);
    TEST_ASSERT_TRUE(esperar_ate_ciclos(5, ESPERA_CICLOS_TETO_MS));

    task_roda_stats_t st;
    ASSERT_ESP_OK(task_roda_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.amostras_descartadas >= 2, "esperava amostras descartadas");
    TEST_ASSERT_EQUAL_UINT32(0, st.falhas);
}

TEST_CASE("rajada de pulsos implausivel e descartada", TAG_INTEG) {
    fixture_silenciar_modulos(ESP_LOG_ERROR);    /* o aviso de descarte é esperado */
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    for (int i = 0; i < PULSOS_RAJADA; i++) { pulso_hall(ESPACO_RAPIDO_TICKS); }   /* cerca de 150 km/h */
    esperar_ciclos_do_periodo(2, PERIODO_TESTE_MS);

    task_roda_stats_t st;
    ASSERT_ESP_OK(task_roda_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.leituras_implausiveis >= 1, "a rajada deveria ter sido rejeitada");
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.velocidade_kmh <= VELOCIDADE_MAX_PLAUSIVEL_KMH);
}

TEST_CASE("a pilha da task tem sobra depois de varios ciclos", TAG_INTEG) {
    iniciar_roda(PERIODO_RAPIDO_MS, NULL);
    TEST_ASSERT_TRUE(esperar_ate_ciclos(5, ESPERA_CICLOS_TETO_MS));
    TEST_ASSERT_TRUE_MESSAGE(task_roda_stack_livre_bytes() >= STACK_MARGEM_MIN_BYTES,
                             "pilha apertada: aumente STACK_RODA_BYTES");
}

/*
 * ============================================================================
 *  COMPORTAMENTO ESPERADO EM EXECUÇÃO
 * ============================================================================
 *  1. Com os módulos dos GPIO 25, 26, 27 e 33 desconectados, executar por
 *     tag: [logica] (14), [hw] (9), [integ] (11): 34 testes.
 *  2. No log do [integ] aparece, a cada início da task, a linha
 *     "task_roda: iniciada (prio 3, periodo 200 ms, janela 4 amostras,
 *     roda 2100 mm)" (valores padrão). Não há log por ciclo.
 *  3. O teste de rajada provoca o aviso "amostra descartada" (nível W),
 *     suprimido pela fixture; trata-se do comportamento sob teste.
 *  4. Os testes de temporização duram de 1 s a 2 s cada, correspondentes à
 *     duração real dos ciclos.
 *
 * ============================================================================
 *  RESTRIÇÕES E CUIDADOS DE USO
 * ============================================================================
 *  1. `vTaskDelay` em task periódica torna o período igual a P mais o tempo
 *     de trabalho, e o erro se acumula (deriva); a task usa
 *     `xTaskDelayUntil`.
 *  2. Período que não seja múltiplo do *tick* acumula erro de
 *     arredondamento mesmo com `xTaskDelayUntil`.
 *  3. Dividir pelos 500 ms nominais, e não pelo intervalo medido, produz
 *     velocidade incorreta sempre que um ciclo atrasa.
 *  4. Ignorar o retorno de `xTaskDelayUntil` deixaria ciclos atrasados sem
 *     registro.
 *  5. Ler o contador do Hall e zerá-lo em dois passos perde pulsos; a
 *     coleta é atômica.
 *  6. Em baixa velocidade, uma janela única de 500 ms tem resolução de
 *     15,12 km/h por pulso (roda de 2100 mm, 1 ímã); a sequência
 *     "0, 15, 0, 15" é quantização, não defeito. A janela móvel atenua o
 *     efeito.
 *  7. Sem filtragem de plausibilidade, um ruído seria publicado como
 *     velocidade de centenas de km/h.
 *  8. `xQueueSend` com `portMAX_DELAY` na fila da Telemetria subordinaria a
 *     medição à task de menor prioridade.
 *  9. A referência de `xTaskDelayUntil` (`xLastWakeTime`) deve ser
 *     inicializada uma única vez, antes do laço; reinicializá-la a cada
 *     ciclo anula o período fixo.
 * 10. O gancho de ciclo (`gancho_ciclo`) destina-se apenas aos testes e deve
 *     permanecer NULL no firmware.
 * ============================================================================
 */
