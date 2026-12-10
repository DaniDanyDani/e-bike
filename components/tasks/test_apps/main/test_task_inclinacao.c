/*
 * ============================================================================
 *  test_task_inclinacao.c  -  Testes da Task Inclinação
 * ============================================================================
 *  GRUPOS
 *    [logica]  task_inclinacao_transicao (pura).
 *    [hw]      ciclo de vida da task.
 *    [integ]   LOOPBACK no pino da inclinação (GPIO 33): o teste "inclina".
 *              ⚠ DESCONECTE o módulo KY-020.
 *  A debounce em si (contagem de amostras) já é testada em test_sensors.c;
 *  aqui testamos a task que a USA.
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

#define TAG_LOGICA  "[task_inclinacao][logica]"
#define TAG_HW      "[task_inclinacao][hw]"
#define TAG_INTEG   "[task_inclinacao][integ]"

#define ASSERT_ESP(esperado, expressao)                                        \
    do {                                                                       \
        esp_err_t err_assert_ = (expressao);                                   \
        TEST_ASSERT_EQUAL_MESSAGE((esperado), err_assert_,                     \
                                  esp_err_to_name(err_assert_));               \
    } while (0)
#define ASSERT_ESP_OK(expressao)  ASSERT_ESP(ESP_OK, (expressao))

#define PIN_INCL   ((gpio_num_t)CONFIG_BIKE_GPIO_INCLINACAO)
#ifdef CONFIG_BIKE_INCLINACAO_ATIVO_ALTO
#define NIVEL_INCL_ATIVO    1
#define NIVEL_INCL_OCIOSO   0
#else
#define NIVEL_INCL_ATIVO    0
#define NIVEL_INCL_OCIOSO   1
#endif

/* Constantes de teste */
#define PERIODO_TESTE_MS     100
#define AMOSTRAS             CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO
#define ESPERA_EVENTO_MS     ((AMOSTRAS + 3) * PERIODO_TESTE_MS)   /* confirma + folga */
#define ESPERA_SEM_EVENTO_MS ((AMOSTRAS + 3) * PERIODO_TESTE_MS)
#define JITTER_US            25000                                  /* ~2,5 ticks */
#define FILA_PEQUENA         1U
#define JANELA_CICLOS_MS     1050
#define CICLOS_MIN           9
#define CICLOS_MAX           11
#define STACK_MARGEM_MIN_BYTES 256U

static void iniciar_task(void)
{
    const task_inclinacao_cfg_t c = { .fila_eventos = g_q_eventos, .periodo_ms = PERIODO_TESTE_MS };
    ASSERT_ESP_OK(task_inclinacao_start(&c));
}

static void inclinar(void)   { ESP_ERROR_CHECK(gpio_set_level(PIN_INCL, NIVEL_INCL_ATIVO)); }
static void endireitar(void) { ESP_ERROR_CHECK(gpio_set_level(PIN_INCL, NIVEL_INCL_OCIOSO)); }

static bool receber_evento(evento_t *e, int espera_ms)
{
    return xQueueReceive(g_q_eventos, e, pdMS_TO_TICKS(espera_ms)) == pdTRUE;
}

/* ============================================================================
 *  [logica] task_inclinacao_transicao
 * ========================================================================== */

TEST_CASE("transicao: false para true gera PERIGOSA", TAG_LOGICA)
{
    evento_tipo_t ev = EVT_FREIO_SOLTO;   /* valor "lixo" para provar que é sobrescrito */
    TEST_ASSERT_TRUE(task_inclinacao_transicao(false, true, &ev));
    TEST_ASSERT_EQUAL(EVT_INCLINACAO_PERIGOSA, ev);
}

TEST_CASE("transicao: true para false gera NORMAL", TAG_LOGICA)
{
    evento_tipo_t ev = EVT_FREIO_SOLTO;
    TEST_ASSERT_TRUE(task_inclinacao_transicao(true, false, &ev));
    TEST_ASSERT_EQUAL(EVT_INCLINACAO_NORMAL, ev);
}

TEST_CASE("transicao: sem mudanca nao gera evento e nao toca na saida", TAG_LOGICA)
{
    evento_tipo_t ev = EVT_FREIO_SOLTO;
    TEST_ASSERT_FALSE(task_inclinacao_transicao(false, false, &ev));
    TEST_ASSERT_FALSE(task_inclinacao_transicao(true, true, &ev));
    TEST_ASSERT_EQUAL(EVT_FREIO_SOLTO, ev);
}

TEST_CASE("transicao: saida NULL nao quebra", TAG_LOGICA)
{
    TEST_ASSERT_FALSE(task_inclinacao_transicao(false, true, NULL));
}

/* ============================================================================
 *  [hw] ciclo de vida
 * ========================================================================== */

TEST_CASE("start com cfg NULL retorna INVALID_ARG", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_inclinacao_start(NULL));
}

TEST_CASE("start com fila NULL retorna INVALID_ARG", TAG_HW)
{
    const task_inclinacao_cfg_t c = { .fila_eventos = NULL, .periodo_ms = 0 };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_inclinacao_start(&c));
}

TEST_CASE("start com periodo abaixo do minimo retorna INVALID_ARG", TAG_HW)
{
    const task_inclinacao_cfg_t c = { .fila_eventos = g_q_eventos,
                                      .periodo_ms = INCLINACAO_PERIODO_MIN_MS - portTICK_PERIOD_MS };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_inclinacao_start(&c));
}

TEST_CASE("start com periodo nao multiplo do tick retorna INVALID_ARG", TAG_HW)
{
    const task_inclinacao_cfg_t c = { .fila_eventos = g_q_eventos, .periodo_ms = 255 };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_inclinacao_start(&c));
}

TEST_CASE("start duplo retorna INVALID_STATE", TAG_HW)
{
    iniciar_task();
    fixture_silenciar_modulos(ESP_LOG_NONE);
    const task_inclinacao_cfg_t c = { .fila_eventos = g_q_eventos, .periodo_ms = PERIODO_TESTE_MS };
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_inclinacao_start(&c));
}

TEST_CASE("stop sem start retorna INVALID_STATE", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_inclinacao_stop());
}

TEST_CASE("start, stop e start de novo funcionam", TAG_HW)
{
    iniciar_task();
    ASSERT_ESP_OK(task_inclinacao_stop());
    iniciar_task();
}

TEST_CASE("stats com ponteiro NULL retorna INVALID_ARG", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_inclinacao_stats_obter(NULL));
}

TEST_CASE("pilha livre vale 0 quando a task nao existe", TAG_HW)
{
    TEST_ASSERT_EQUAL_UINT32(0, task_inclinacao_stack_livre_bytes());
}

/* ============================================================================
 *  [integ] comportamento (loopback)
 * ========================================================================== */

TEST_CASE("em repouso nao ha evento e o bike_state fica normal", TAG_INTEG)
{
    iniciar_task();
    evento_t e;
    TEST_ASSERT_FALSE_MESSAGE(receber_evento(&e, ESPERA_SEM_EVENTO_MS), "evento sem motivo");

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FALSE(s.inclinada);
}

TEST_CASE("inclinar e manter gera o evento PERIGOSA", TAG_INTEG)
{
    iniciar_task();
    inclinar();
    evento_t e;
    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&e, ESPERA_EVENTO_MS), "inclinacao nao confirmada");
    TEST_ASSERT_EQUAL(EVT_INCLINACAO_PERIGOSA, e.tipo);
}

TEST_CASE("inclinar e manter atualiza o bike_state", TAG_INTEG)
{
    iniciar_task();
    inclinar();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.inclinada);
}

TEST_CASE("endireitar gera o evento NORMAL", TAG_INTEG)
{
    iniciar_task();
    inclinar();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));    /* pré-condição */

    endireitar();
    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&e, ESPERA_EVENTO_MS), "volta ao normal nao confirmada");
    TEST_ASSERT_EQUAL(EVT_INCLINACAO_NORMAL, e.tipo);
}

TEST_CASE("endireitar atualiza o bike_state", TAG_INTEG)
{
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

TEST_CASE("inclinacao curta demais (menos de N amostras) e ignorada", TAG_INTEG)
{
    if (AMOSTRAS < 2) {
        TEST_IGNORE_MESSAGE("requer BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO >= 2");
    }
    iniciar_task();
    /* Segura por menos que (N-1) períodos: cobre no máximo N-1 amostras. */
    inclinar();
    vTaskDelay(pdMS_TO_TICKS((AMOSTRAS - 1) * PERIODO_TESTE_MS - 30));
    endireitar();

    evento_t e;
    TEST_ASSERT_FALSE_MESSAGE(receber_evento(&e, ESPERA_SEM_EVENTO_MS), "pulso curto virou evento");
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FALSE(s.inclinada);
}

TEST_CASE("a confirmacao leva de N-1 a N+1 periodos", TAG_INTEG)
{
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

TEST_CASE("o periodo de leitura e respeitado (xTaskDelayUntil)", TAG_INTEG)
{
    iniciar_task();
    vTaskDelay(pdMS_TO_TICKS(JANELA_CICLOS_MS));
    task_inclinacao_stats_t st;
    ASSERT_ESP_OK(task_inclinacao_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.ciclos >= CICLOS_MIN && st.ciclos <= CICLOS_MAX,
                             "numero de ciclos fora do esperado para a janela");
}

TEST_CASE("fila de eventos cheia: descarta, conta e o bike_state segue correto", TAG_INTEG)
{
    vQueueDelete(g_q_eventos);
    g_q_eventos = xQueueCreate(FILA_PEQUENA, EVENTO_ITEM_SIZE);   /* ninguém esvazia */
    TEST_ASSERT_NOT_NULL(g_q_eventos);
    fixture_silenciar_modulos(ESP_LOG_ERROR);                     /* o LOGW é esperado */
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

TEST_CASE("falha de leitura: conta, mantem o estado e a task continua", TAG_INTEG)
{
    iniciar_task();
    fixture_silenciar_modulos(ESP_LOG_NONE);          /* o LOGE de falha é esperado */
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

TEST_CASE("a pilha da task tem sobra depois de varias confirmacoes", TAG_INTEG)
{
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
 *  O QUE OBSERVAR AO RODAR
 * ============================================================================
 *  1. DESCONECTE o KY-020 (GPIO 33). Rode por tag: [task_inclinacao][logica]
 *     (4), [hw] (9), [integ] (11): 24 testes novos. Rode também as outras
 *     tags do tasks para conferir a fixture alterada (Freio 27 + Roda 34).
 *  2. No log: "task_inclinacao: inclinacao PERIGOSA" ~300-400 ms depois de o
 *     teste mudar o pino, e "inclinacao normal" na volta.
 *  3. O teste de falha mostra UM "E ... falha ao ler" (silenciado aqui).
 *
 * ============================================================================
 *  ARMADILHAS COMUNS
 * ============================================================================
 *  1. Usar interrupção na chave de esfera: rajada de eventos por ressalto.
 *  2. Agir na primeira leitura divergente (sem filtro): um solavanco derruba
 *     a assistência por um instante.
 *  3. Guardar o estado do filtro em variável global: duas tasks poderiam
 *     corrompê-lo. Aqui ele é local à task.
 *  4. Atualizar o bike_state DEPOIS de enviar o evento: a Assistência lê um
 *     estado velho ao reagir ao evento.
 *  5. Tratar falha de leitura como "false": um sensor solto "endireitaria" a
 *     bicicleta. Mantenha o último estado e conte a falha.
 *  6. Logar a falha em todo ciclo: a 5 Hz o terminal fica ilegível.
 *  7. Confiar só no evento: se ele for descartado, a informação some. O nível
 *     fica sempre no bike_state.
 *
 * ============================================================================
 *  EXERCÍCIO SUGERIDO
 * ============================================================================
 *  Histerese assimétrica: hoje entrar em "perigosa" e voltar a "normal"
 *  exigem o mesmo número de amostras. Para segurança, é melhor confirmar a
 *  inclinação RÁPIDO (2 amostras) e liberar DEVAGAR (6 amostras). Altere
 *  sensors_debounce_passo (ou crie uma variante) para aceitar dois limites
 *  e escreva ANTES os testes puros. Pergunta: por que falhar "para o lado
 *  seguro" justifica uma regra assimétrica, e que custo isso tem para o
 *  ciclista?
 * ============================================================================
 */