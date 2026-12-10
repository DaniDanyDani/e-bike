/*
 * ============================================================================
 *  test_task_inclinacao.c  -  Testes da Task Inclinação (task_inclinacao.c)
 * ============================================================================
 *
 *  OBJETIVO DO GRUPO
 *    Verificar a função pura de transição (`task_inclinacao_transicao`), o
 *    ciclo de vida da task e, com o pino da inclinação acionado em laço de
 *    retorno, a confirmação por contagem de amostras, a geração de eventos
 *    apenas na transição, a atualização do bike_state, a rejeição de
 *    inclinações curtas, o período de leitura, o descarte contado com a fila
 *    cheia, o tratamento de falha de leitura e a margem de pilha. O filtro de
 *    contagem em si (`sensors_debounce_passo`) é testado em
 *    components/sensors/test_apps/main/test_sensors.c; aqui se testa a task
 *    que o utiliza. Estrutura Arrange-Act-Assert.
 *
 *  TAGS
 *    `[task_inclinacao][logica]` (macro `TAG_LOGICA`):
 *        `task_inclinacao_transicao`.
 *    `[task_inclinacao][hw]` (macro `TAG_HW`): ciclo de vida (start/stop,
 *        stats, pilha).
 *    `[task_inclinacao][integ]` (macro `TAG_INTEG`): integração com laço de
 *        retorno (*loopback*) no pino da inclinação: o teste simula a
 *        inclinação escrevendo o nível ativo.
 *
 *  PRECONDIÇÕES DE HARDWARE
 *    - `[logica]`: apenas a placa ESP32.
 *    - `[hw]` e `[integ]`: desconectar os módulos dos GPIO 25, 26, 27 e 33
 *      (valores padrão do menuconfig), colocados em laço de retorno pela
 *      fixture; em particular, o módulo de inclinação (GPIO 33).
 *
 *  FIXTURE
 *    `setUp` e `tearDown` estão em test_fixture.c. Os testes iniciam a task
 *    com período de 100 ms (`PERIODO_TESTE_MS`), diferente do padrão de
 *    200 ms, para encurtar a execução. O teste de fila cheia substitui
 *    `g_q_eventos` por uma fila de 1 posição; o teste de falha de leitura
 *    chama `sensors_deinit` (o sensors é reinicializado no `setUp` seguinte).
 *
 *  O QUE CADA TEST_CASE VERIFICA (24 casos: 4 `[logica]`, 9 `[hw]`, 11 `[integ]`)
 *    [logica] transição
 *      "transicao: false para true gera PERIGOSA"
 *      "transicao: true para false gera NORMAL"
 *      "transicao: sem mudanca nao gera evento e nao toca na saida"
 *      "transicao: saida NULL nao quebra"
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
 *    [integ] laço de retorno no pino da inclinação
 *      "em repouso nao ha evento e o bike_state fica normal"
 *      "inclinar e manter gera o evento PERIGOSA"
 *      "inclinar e manter atualiza o bike_state"
 *      "endireitar gera o evento NORMAL"
 *      "endireitar atualiza o bike_state"
 *      "inclinacao curta demais (menos de N amostras) e ignorada"
 *                         ignorado se BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO < 2.
 *      "a confirmacao leva de N-1 a N+1 periodos"         tolerância de 25 ms.
 *      "o periodo de leitura e respeitado (xTaskDelayUntil)"
 *                         9 a 11 ciclos em 1050 ms.
 *      "fila de eventos cheia: descarta, conta e o bike_state segue correto"
 *      "falha de leitura: conta, mantem o estado e a task continua"
 *      "a pilha da task tem sobra depois de varias confirmacoes"  >= 256 bytes.
 *
 *  Comportamento esperado em execução e restrições de uso: final do arquivo.
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "unity.h"

#include "bike_state.h"
#include "sensors.h"
#include "task_inclinacao.h"
#include "tasks_config.h"
#include "tasks_eventos.h"
#include "test_fixture.h"

/* Etiquetas do menu do Unity: permitem executar cada grupo separadamente. */
#define TAG_LOGICA  "[task_inclinacao][logica]"
#define TAG_HW      "[task_inclinacao][hw]"
#define TAG_INTEG   "[task_inclinacao][integ]"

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

/* Pino da inclinação e níveis ativo e ocioso, conforme a polaridade do
 * menuconfig (CONFIG_BIKE_INCLINACAO_ATIVO_ALTO). */
#define PIN_INCL   ((gpio_num_t)CONFIG_BIKE_GPIO_INCLINACAO)
#ifdef CONFIG_BIKE_INCLINACAO_ATIVO_ALTO
#define NIVEL_INCL_ATIVO    1
#define NIVEL_INCL_OCIOSO   0
#else
#define NIVEL_INCL_ATIVO    0
#define NIVEL_INCL_OCIOSO   1
#endif

/* ---------------------------------------------------------------------------
 * Constantes de teste.
 *   PERIODO_TESTE_MS      : 100 ms, período da task nos testes.
 *   AMOSTRAS              : N, amostras de confirmação do menuconfig (padrão 3).
 *   ESPERA_EVENTO_MS      : (N + 3) períodos: confirmação mais folga.
 *   ESPERA_SEM_EVENTO_MS  : (N + 3) períodos, espera que demonstra ausência
 *                           de evento.
 *   JITTER_US             : 25 000 us (cerca de 2,5 ticks), tolerância de tempo.
 *   FILA_PEQUENA          : 1 posição, no teste de fila cheia.
 *   JANELA_CICLOS_MS      : 1050 ms de observação no teste de período.
 *   CICLOS_MIN, CICLOS_MAX: 9 e 11 ciclos aceitos nessa janela.
 *   STACK_MARGEM_MIN_BYTES: 256 bytes, sobra mínima de pilha exigida.
 * ------------------------------------------------------------------------- */
#define PERIODO_TESTE_MS     100
#define AMOSTRAS             CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO
#define ESPERA_EVENTO_MS     ((AMOSTRAS + 3) * PERIODO_TESTE_MS)   /* confirmação + folga */
#define ESPERA_SEM_EVENTO_MS ((AMOSTRAS + 3) * PERIODO_TESTE_MS)
#define JITTER_US            25000                                  /* ~2,5 ticks */
#define FILA_PEQUENA         1U
#define JANELA_CICLOS_MS     1050
#define CICLOS_MIN           9
#define CICLOS_MAX           11
#define STACK_MARGEM_MIN_BYTES 256U

/**
 * @brief Inicia a Task Inclinação com período de `PERIODO_TESTE_MS` e exige
 *        ESP_OK.
 *
 * @par Contexto de execução
 * Task do Unity. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - fila `g_q_eventos`: produzida pela task; o teste a consome.
 *
 * @par Chamada por
 * Testes `[hw]` e `[integ]` deste arquivo.
 */
static void iniciar_task(void) {
    const task_inclinacao_cfg_t c = { .fila_eventos = g_q_eventos, .periodo_ms = PERIODO_TESTE_MS };
    ASSERT_ESP_OK(task_inclinacao_start(&c));
}

/**
 * @brief Coloca o pino da inclinação no nível ativo (`inclinar`) ou ocioso
 *        (`endireitar`), pelo laço de retorno.
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueante.
 *
 * @par Recursos compartilhados
 * - pino `PIN_INCL` (GPIO): lido periodicamente pela Task Inclinação.
 *
 * @par Chamada por
 * Testes `[integ]` deste arquivo.
 */
static void inclinar(void)   { ESP_ERROR_CHECK(gpio_set_level(PIN_INCL, NIVEL_INCL_ATIVO)); }
static void endireitar(void) { ESP_ERROR_CHECK(gpio_set_level(PIN_INCL, NIVEL_INCL_OCIOSO)); }

/**
 * @brief Aguarda um evento da Task Inclinação na fila de eventos.
 *
 * @param e         Destino do evento (alocado pelo chamador).
 * @param espera_ms Tempo máximo de espera, em ms.
 * @return true se um evento foi recebido dentro do prazo.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante por até `espera_ms`.
 *
 * @par Recursos compartilhados
 * - fila `g_q_eventos`: o teste atua como consumidor no lugar da Task
 *   Assistência.
 *
 * @par Chamada por
 * Testes `[integ]` deste arquivo.
 */
static bool receber_evento(evento_t *e, int espera_ms) {
    return xQueueReceive(g_q_eventos, e, pdMS_TO_TICKS(espera_ms)) == pdTRUE;
}

/* ============================================================================
 *  [logica] task_inclinacao_transicao
 * ========================================================================== */

TEST_CASE("transicao: false para true gera PERIGOSA", TAG_LOGICA) {
    evento_tipo_t ev = EVT_FREIO_SOLTO;   /* valor arbitrário, para demonstrar a sobrescrita */
    TEST_ASSERT_TRUE(task_inclinacao_transicao(false, true, &ev));
    TEST_ASSERT_EQUAL(EVT_INCLINACAO_PERIGOSA, ev);
}

TEST_CASE("transicao: true para false gera NORMAL", TAG_LOGICA) {
    evento_tipo_t ev = EVT_FREIO_SOLTO;
    TEST_ASSERT_TRUE(task_inclinacao_transicao(true, false, &ev));
    TEST_ASSERT_EQUAL(EVT_INCLINACAO_NORMAL, ev);
}

TEST_CASE("transicao: sem mudanca nao gera evento e nao toca na saida", TAG_LOGICA) {
    evento_tipo_t ev = EVT_FREIO_SOLTO;
    TEST_ASSERT_FALSE(task_inclinacao_transicao(false, false, &ev));
    TEST_ASSERT_FALSE(task_inclinacao_transicao(true, true, &ev));
    TEST_ASSERT_EQUAL(EVT_FREIO_SOLTO, ev);
}

TEST_CASE("transicao: saida NULL nao quebra", TAG_LOGICA) {
    TEST_ASSERT_FALSE(task_inclinacao_transicao(false, true, NULL));
}

/* ============================================================================
 *  [hw] ciclo de vida
 * ========================================================================== */

TEST_CASE("start com cfg NULL retorna INVALID_ARG", TAG_HW) {
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_inclinacao_start(NULL));
}

TEST_CASE("start com fila NULL retorna INVALID_ARG", TAG_HW) {
    const task_inclinacao_cfg_t c = { .fila_eventos = NULL, .periodo_ms = 0 };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_inclinacao_start(&c));
}

TEST_CASE("start com periodo abaixo do minimo retorna INVALID_ARG", TAG_HW) {
    const task_inclinacao_cfg_t c = { .fila_eventos = g_q_eventos,
                                      .periodo_ms = INCLINACAO_PERIODO_MIN_MS - portTICK_PERIOD_MS };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_inclinacao_start(&c));
}

TEST_CASE("start com periodo nao multiplo do tick retorna INVALID_ARG", TAG_HW) {
    const task_inclinacao_cfg_t c = { .fila_eventos = g_q_eventos, .periodo_ms = 255 };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_inclinacao_start(&c));
}

TEST_CASE("start duplo retorna INVALID_STATE", TAG_HW) {
    iniciar_task();
    fixture_silenciar_modulos(ESP_LOG_NONE);
    const task_inclinacao_cfg_t c = { .fila_eventos = g_q_eventos, .periodo_ms = PERIODO_TESTE_MS };
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_inclinacao_start(&c));
}

TEST_CASE("stop sem start retorna INVALID_STATE", TAG_HW) {
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_inclinacao_stop());
}

TEST_CASE("start, stop e start de novo funcionam", TAG_HW) {
    iniciar_task();
    ASSERT_ESP_OK(task_inclinacao_stop());
    iniciar_task();
}

TEST_CASE("stats com ponteiro NULL retorna INVALID_ARG", TAG_HW) {
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_inclinacao_stats_obter(NULL));
}

TEST_CASE("pilha livre vale 0 quando a task nao existe", TAG_HW) {
    TEST_ASSERT_EQUAL_UINT32(0, task_inclinacao_stack_livre_bytes());
}

/* ============================================================================
 *  [integ] comportamento (loopback)
 * ========================================================================== */

TEST_CASE("em repouso nao ha evento e o bike_state fica normal", TAG_INTEG) {
    iniciar_task();
    evento_t e;
    TEST_ASSERT_FALSE_MESSAGE(receber_evento(&e, ESPERA_SEM_EVENTO_MS), "evento sem motivo");

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FALSE(s.inclinada);
}

TEST_CASE("inclinar e manter gera o evento PERIGOSA", TAG_INTEG) {
    iniciar_task();
    inclinar();
    evento_t e;
    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&e, ESPERA_EVENTO_MS), "inclinacao nao confirmada");
    TEST_ASSERT_EQUAL(EVT_INCLINACAO_PERIGOSA, e.tipo);
}

TEST_CASE("inclinar e manter atualiza o bike_state", TAG_INTEG) {
    iniciar_task();
    inclinar();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.inclinada);
}

TEST_CASE("endireitar gera o evento NORMAL", TAG_INTEG) {
    iniciar_task();
    inclinar();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));    /* precondição */

    endireitar();
    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&e, ESPERA_EVENTO_MS), "volta ao normal nao confirmada");
    TEST_ASSERT_EQUAL(EVT_INCLINACAO_NORMAL, e.tipo);
}

TEST_CASE("endireitar atualiza o bike_state", TAG_INTEG) {
    iniciar_task();
    inclinar();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    endireitar();
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FALSE(s.inclinada);
}

TEST_CASE("inclinacao curta demais (menos de N amostras) e ignorada", TAG_INTEG) {
    if (AMOSTRAS < 2) {
        TEST_IGNORE_MESSAGE("requer BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO >= 2");
    }
    iniciar_task();
    /* Mantém por menos de (N-1) períodos: cobre no máximo N-1 amostras. */
    inclinar();
    vTaskDelay(pdMS_TO_TICKS((AMOSTRAS - 1) * PERIODO_TESTE_MS - 30));
    endireitar();

    evento_t e;
    TEST_ASSERT_FALSE_MESSAGE(receber_evento(&e, ESPERA_SEM_EVENTO_MS), "pulso curto virou evento");
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FALSE(s.inclinada);
}

TEST_CASE("a confirmacao leva de N-1 a N+1 periodos", TAG_INTEG) {
    iniciar_task();
    const int64_t t0 = esp_timer_get_time();
    inclinar();

    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    const int64_t atraso_us = e.t_us - t0;
    const int64_t min_us = (int64_t)(AMOSTRAS - 1) * PERIODO_TESTE_MS * 1000 - JITTER_US;
    const int64_t max_us = (int64_t)(AMOSTRAS + 1) * PERIODO_TESTE_MS * 1000 + JITTER_US;
    TEST_ASSERT_TRUE_MESSAGE(atraso_us >= min_us, "confirmou cedo demais: filtro nao esta contando");
    TEST_ASSERT_TRUE_MESSAGE(atraso_us <= max_us, "confirmou tarde demais");
}

TEST_CASE("o periodo de leitura e respeitado (xTaskDelayUntil)", TAG_INTEG) {
    iniciar_task();
    vTaskDelay(pdMS_TO_TICKS(JANELA_CICLOS_MS));
    task_inclinacao_stats_t st;
    ASSERT_ESP_OK(task_inclinacao_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.ciclos >= CICLOS_MIN && st.ciclos <= CICLOS_MAX,
                             "numero de ciclos fora do esperado para a janela");
}

TEST_CASE("fila de eventos cheia: descarta, conta e o bike_state segue correto", TAG_INTEG) {
    vQueueDelete(g_q_eventos);
    g_q_eventos = xQueueCreate(FILA_PEQUENA, EVENTO_ITEM_SIZE);   /* nenhuma task esvazia */
    TEST_ASSERT_NOT_NULL(g_q_eventos);
    fixture_silenciar_modulos(ESP_LOG_ERROR);                     /* o aviso é esperado */
    iniciar_task();

    inclinar();
    vTaskDelay(pdMS_TO_TICKS(ESPERA_EVENTO_MS));      /* evento 1 ocupa a fila */
    endireitar();
    vTaskDelay(pdMS_TO_TICKS(ESPERA_EVENTO_MS));      /* evento 2 não cabe     */

    task_inclinacao_stats_t st;
    ASSERT_ESP_OK(task_inclinacao_stats_obter(&st));
    TEST_ASSERT_EQUAL_UINT32(1, st.eventos_descartados);
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FALSE_MESSAGE(s.inclinada, "estado deveria ter voltado a normal mesmo sem o evento");
}

TEST_CASE("falha de leitura: conta, mantem o estado e a task continua", TAG_INTEG) {
    iniciar_task();
    fixture_silenciar_modulos(ESP_LOG_NONE);          /* o erro de falha é esperado */
    ASSERT_ESP_OK(sensors_deinit());                  /* a leitura passa a falhar    */
    vTaskDelay(pdMS_TO_TICKS(3 * PERIODO_TESTE_MS + 50));

    task_inclinacao_stats_t st;
    ASSERT_ESP_OK(task_inclinacao_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.falhas >= 2, "esperava falhas contadas");
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FALSE(s.inclinada);
    ASSERT_ESP_OK(task_inclinacao_stop());            /* não travou */
}

TEST_CASE("a pilha da task tem sobra depois de varias confirmacoes", TAG_INTEG) {
    iniciar_task();
    inclinar();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    endireitar();
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_TRUE_MESSAGE(task_inclinacao_stack_livre_bytes() >= STACK_MARGEM_MIN_BYTES,
                             "pilha apertada: aumente STACK_INCLINACAO_BYTES");
}

/*
 * ============================================================================
 *  COMPORTAMENTO ESPERADO EM EXECUÇÃO
 * ============================================================================
 *  1. Com os módulos dos GPIO 25, 26, 27 e 33 desconectados, executar por
 *     tag: [logica] (4), [hw] (9), [integ] (11): 24 testes.
 *  2. No log aparece "task_inclinacao: inclinacao PERIGOSA" entre 200 ms e
 *     400 ms após a mudança do pino (N = 3 amostras, padrão, com o período de
 *     teste de 100 ms), e "inclinacao normal" no retorno.
 *  3. O teste de falha de leitura provoca uma única mensagem de erro
 *     "falha ao ler o sensor de inclinacao" (nível E), suprimida pela
 *     fixture.
 *
 * ============================================================================
 *  RESTRIÇÕES E CUIDADOS DE USO
 * ============================================================================
 *  1. Interrupção na chave de esfera produziria rajadas de eventos por
 *     ressalto; o sensor é lido por amostragem periódica.
 *  2. Agir na primeira leitura divergente, sem filtro, faria um solavanco
 *     interromper a assistência momentaneamente.
 *  3. O estado do filtro é local à task; em variável global, poderia ser
 *     corrompido por acesso concorrente.
 *  4. O bike_state é atualizado antes do envio do evento; na ordem inversa,
 *     a Assistência poderia ler um estado desatualizado ao reagir ao evento.
 *  5. Falha de leitura tratada como "false" faria um sensor solto
 *     "endireitar" a bicicleta; a task mantém o último estado e conta a
 *     falha.
 *  6. Registrar a falha a cada ciclo (5 Hz no período padrão de 200 ms)
 *     tornaria o console ilegível; a mensagem é emitida uma vez por
 *     sequência de falhas.
 *  7. O evento pode ser descartado; por isso o nível permanece sempre
 *     disponível no bike_state.
 * ============================================================================
 */
