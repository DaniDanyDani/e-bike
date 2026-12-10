/*
 * ============================================================================
 *  test_task_roda.c  -  Testes da Task Roda
 * ============================================================================
 *  GRUPOS
 *    [logica]  funções puras (velocidade, janela móvel, plausibilidade).
 *    [hw]      ciclo de vida da task.
 *    [integ]   LOOPBACK no pino do Hall (o teste gera os pulsos).
 *              ⚠ DESCONECTE o módulo do Hall (GPIO 26).
 *  Os testes assumem os padrões do Kconfig (roda de 2100 mm, 1 ímã). Se
 *  mudar esses valores, ajuste PULSO_*.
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

#define TAG_LOGICA  "[task_roda][logica]"
#define TAG_HW      "[task_roda][hw]"
#define TAG_INTEG   "[task_roda][integ]"

#define ASSERT_ESP(esperado, expressao)                                        \
    do {                                                                       \
        esp_err_t err_assert_ = (expressao);                                   \
        TEST_ASSERT_EQUAL_MESSAGE((esperado), err_assert_,                     \
                                  esp_err_to_name(err_assert_));               \
    } while (0)
#define ASSERT_ESP_OK(expressao)  ASSERT_ESP(ESP_OK, (expressao))

#define PIN_HALL   ((gpio_num_t)CONFIG_BIKE_GPIO_HALL)
#ifdef CONFIG_BIKE_HALL_BORDA_DESCIDA
#define NIVEL_HALL_OCIOSO   1
#define NIVEL_HALL_OUTRO    0
#else
#define NIVEL_HALL_OCIOSO   0
#define NIVEL_HALL_OUTRO    1
#endif

/* Constantes de teste */
#define PERIODO_TESTE_MS     200     /* 1 pulso/200 ms = 37,8 km/h: plausível */
#define PERIODO_RAPIDO_MS    100     /* testes de temporização             */
#define N_PULSOS             3
#define ESPACO_LENTO_TICKS   30      /* 300 ms entre pulsos: plausível     */
#define ESPACO_RAPIDO_TICKS  3       /* pulsos a cada ~50 ms: implausível  */
#define PULSOS_RAJADA        10
#define PULSO_ALTO_TICKS     2       /* tempo no nível "outro" (> debounce 10 ms) */
#define GANCHO_NORMAL_MS     30      /* ciclo que "trabalha" 30 ms          */
#define GANCHO_LENTO_MS      150     /* ciclo MAIOR que o período (100 ms)  */
#define CICLOS_DRIFT         11
#define CICLOS_ATRASO        6
#define DRIFT_TOLERANCIA_US  20000   /* 2 ticks: jitter de 1ª e última leitura */
#define JITTER_AMOSTRAS_US   25000   /* variação aceita entre amostras     */
#define ESPERA_CICLOS_TETO_MS 4000
#define STACK_MARGEM_MIN_BYTES 256U
#define FILA_PEQUENA         1U
#define FILA_GRANDE          16U
#define VELOCIDADE_SUJA_KMH  15.0f

static void hook_trabalho_normal(void) { vTaskDelay(MS_PARA_TICKS_CEIL(GANCHO_NORMAL_MS)); }
static void hook_trabalho_lento(void)  { vTaskDelay(MS_PARA_TICKS_CEIL(GANCHO_LENTO_MS)); }

static void iniciar_roda(uint32_t periodo_ms, void (*gancho)(void))
{
    const task_roda_cfg_t c = {
        .fila_telemetria = g_q_telemetria, .periodo_ms = periodo_ms, .gancho_ciclo = gancho,
    };
    ASSERT_ESP_OK(task_roda_start(&c));
}

/* Um pulso do ímã: ocioso -> outro -> ocioso, e depois um espaço. */
static void pulso_hall(int espaco_ticks)
{
    ESP_ERROR_CHECK(gpio_set_level(PIN_HALL, NIVEL_HALL_OUTRO));
    vTaskDelay(PULSO_ALTO_TICKS);
    ESP_ERROR_CHECK(gpio_set_level(PIN_HALL, NIVEL_HALL_OCIOSO));
    vTaskDelay(espaco_ticks);
}

static void esperar_ciclos_do_periodo(unsigned n, uint32_t periodo_ms)
{
    vTaskDelay(pdMS_TO_TICKS(n * periodo_ms + periodo_ms / 2U));   /* bloqueia, sem busy-wait */
}

/* Espera (bloqueando em passos de 20 ms) até a task ter feito n ciclos. */
static bool esperar_ate_ciclos(uint32_t n, int teto_ms)
{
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

TEST_CASE("velocidade: 1 pulso em 500 ms com roda de 2100 mm vale 15,12 km/h", TAG_LOGICA)
{
    /* 2100 mm/500 ms = 4,2 m/s; vezes 3,6 = 15,12 km/h. Conta feita à mão. */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.12f, roda_velocidade_kmh(1, 500, 2100.0f, 1.0f));
}

TEST_CASE("velocidade: zero pulsos vale zero", TAG_LOGICA)
{
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, roda_velocidade_kmh(0, 500, 2100.0f, 1.0f));
}

TEST_CASE("velocidade: dobrar os pulsos dobra a velocidade", TAG_LOGICA)
{
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 30.24f, roda_velocidade_kmh(2, 500, 2100.0f, 1.0f));
}

TEST_CASE("velocidade: dobrar o intervalo divide por dois", TAG_LOGICA)
{
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.56f, roda_velocidade_kmh(1, 1000, 2100.0f, 1.0f));
}

TEST_CASE("velocidade: dois imas por volta dividem a velocidade por dois", TAG_LOGICA)
{
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.56f, roda_velocidade_kmh(1, 500, 2100.0f, 2.0f));
}

TEST_CASE("velocidade: parametros invalidos devolvem NaN", TAG_LOGICA)
{
    TEST_ASSERT_TRUE(isnan(roda_velocidade_kmh(1, 0, 2100.0f, 1.0f)));      /* intervalo 0 */
    TEST_ASSERT_TRUE(isnan(roda_velocidade_kmh(1, 500, 0.0f, 1.0f)));       /* roda 0      */
    TEST_ASSERT_TRUE(isnan(roda_velocidade_kmh(1, 500, 2100.0f, 0.0f)));    /* 0 imas      */
}

/* ============================================================================
 *  [logica] janela móvel
 * ========================================================================== */

TEST_CASE("janela: vazia vale zero", TAG_LOGICA)
{
    roda_janela_t j;
    roda_janela_init(&j, 4);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, roda_janela_velocidade_kmh(&j, 2100.0f, 1.0f));
}

TEST_CASE("janela: soma pulsos e intervalos (1 pulso em 1000 ms = 7,56 km/h)", TAG_LOGICA)
{
    roda_janela_t j;
    roda_janela_init(&j, 4);
    roda_janela_adicionar(&j, 1, 500);
    roda_janela_adicionar(&j, 0, 500);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.56f, roda_janela_velocidade_kmh(&j, 2100.0f, 1.0f));
}

TEST_CASE("janela: cheia descarta a amostra mais antiga", TAG_LOGICA)
{
    roda_janela_t j;
    roda_janela_init(&j, 2);
    roda_janela_adicionar(&j, 9, 500);   /* sai da janela */
    roda_janela_adicionar(&j, 1, 500);
    roda_janela_adicionar(&j, 1, 500);
    /* Só as duas últimas contam: 2 pulsos em 1000 ms = 15,12 km/h. */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.12f, roda_janela_velocidade_kmh(&j, 2100.0f, 1.0f));
}

TEST_CASE("janela: tamanho e limitado a 1..RODA_JANELA_MAX", TAG_LOGICA)
{
    roda_janela_t j;
    roda_janela_init(&j, 0);
    TEST_ASSERT_EQUAL_UINT8(1, j.tamanho);
    roda_janela_init(&j, 200);
    TEST_ASSERT_EQUAL_UINT8(RODA_JANELA_MAX, j.tamanho);
}

TEST_CASE("janela: amostra com intervalo zero e ignorada", TAG_LOGICA)
{
    roda_janela_t j;
    roda_janela_init(&j, 4);
    roda_janela_adicionar(&j, 5, 0);
    TEST_ASSERT_EQUAL_UINT8(0, j.preenchidas);
}

TEST_CASE("janela: ponteiro NULL nao quebra", TAG_LOGICA)
{
    roda_janela_init(NULL, 4);
    roda_janela_adicionar(NULL, 1, 500);
    TEST_ASSERT_TRUE(isnan(roda_janela_velocidade_kmh(NULL, 2100.0f, 1.0f)));
}

/* ============================================================================
 *  [logica] plausibilidade e intervalo
 * ========================================================================== */

TEST_CASE("plausivel: limites 0 e maximo sao validos, acima e invalido", TAG_LOGICA)
{
    TEST_ASSERT_TRUE(roda_velocidade_plausivel(0.0f));
    TEST_ASSERT_TRUE(roda_velocidade_plausivel(VELOCIDADE_MAX_PLAUSIVEL_KMH));
    TEST_ASSERT_FALSE(roda_velocidade_plausivel(VELOCIDADE_MAX_PLAUSIVEL_KMH + 0.1f));
    TEST_ASSERT_FALSE(roda_velocidade_plausivel(-0.1f));
    TEST_ASSERT_FALSE(roda_velocidade_plausivel(NAN));
}

TEST_CASE("intervalo_valido: aceita a partir de 50% do periodo", TAG_LOGICA)
{
    TEST_ASSERT_TRUE(roda_intervalo_valido(250000, 500));     /* exatamente 50 % */
    TEST_ASSERT_FALSE(roda_intervalo_valido(249999, 500));
    TEST_ASSERT_TRUE(roda_intervalo_valido(500000, 500));
}

/* ============================================================================
 *  [hw] ciclo de vida
 * ========================================================================== */

TEST_CASE("start com cfg NULL retorna INVALID_ARG", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_roda_start(NULL));
}

TEST_CASE("start com fila NULL retorna INVALID_ARG", TAG_HW)
{
    const task_roda_cfg_t c = { .fila_telemetria = NULL, .periodo_ms = 0, .gancho_ciclo = NULL };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_roda_start(&c));
}

TEST_CASE("start com periodo abaixo do minimo retorna INVALID_ARG", TAG_HW)
{
    const task_roda_cfg_t c = { .fila_telemetria = g_q_telemetria,
                                .periodo_ms = RODA_PERIODO_MIN_MS - portTICK_PERIOD_MS };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_roda_start(&c));
}

TEST_CASE("start com periodo nao multiplo do tick retorna INVALID_ARG", TAG_HW)
{
    const task_roda_cfg_t c = { .fila_telemetria = g_q_telemetria,
                                .periodo_ms = 255 };   /* 255 % 10 != 0 com tick de 10 ms */
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_roda_start(&c));
}

TEST_CASE("start duplo retorna INVALID_STATE", TAG_HW)
{
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    fixture_silenciar_modulos(ESP_LOG_NONE);
    const task_roda_cfg_t c = { .fila_telemetria = g_q_telemetria, .periodo_ms = PERIODO_TESTE_MS };
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_roda_start(&c));
}

TEST_CASE("stop sem start retorna INVALID_STATE", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_roda_stop());
}

TEST_CASE("start, stop e start de novo funcionam", TAG_HW)
{
    iniciar_roda(PERIODO_RAPIDO_MS, NULL);
    ASSERT_ESP_OK(task_roda_stop());
    iniciar_roda(PERIODO_RAPIDO_MS, NULL);
}

TEST_CASE("stats com ponteiro NULL retorna INVALID_ARG", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_roda_stats_obter(NULL));
}

TEST_CASE("pilha livre vale 0 quando a task nao existe", TAG_HW)
{
    TEST_ASSERT_EQUAL_UINT32(0, task_roda_stack_livre_bytes());
}

/* ============================================================================
 *  [integ] comportamento (loopback no Hall)
 * ========================================================================== */

TEST_CASE("sem pulsos a velocidade no bike_state fica em zero", TAG_INTEG)
{
    ASSERT_ESP_OK(bike_state_set_velocidade(VELOCIDADE_SUJA_KMH, 0));   /* a task tem que sobrescrever */
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    esperar_ciclos_do_periodo(2, PERIODO_TESTE_MS);

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, s.velocidade_kmh);
    TEST_ASSERT_EQUAL_UINT32(0, s.pulsos_total);
}

TEST_CASE("N pulsos do Hall aparecem em pulsos_total", TAG_INTEG)
{
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    for (int i = 0; i < N_PULSOS; i++) { pulso_hall(ESPACO_LENTO_TICKS); }
    esperar_ciclos_do_periodo(2, PERIODO_TESTE_MS);

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_EQUAL_UINT32(N_PULSOS, s.pulsos_total);
}

TEST_CASE("pulsos recentes produzem velocidade maior que zero", TAG_INTEG)
{
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    for (int i = 0; i < N_PULSOS; i++) { pulso_hall(ESPACO_LENTO_TICKS); }
    esperar_ciclos_do_periodo(1, PERIODO_TESTE_MS);   /* o último pulso ainda está na janela */

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.velocidade_kmh > 0.0f);
    TEST_ASSERT_TRUE(s.velocidade_kmh <= VELOCIDADE_MAX_PLAUSIVEL_KMH);
}

TEST_CASE("sem novos pulsos a velocidade volta a zero depois da janela", TAG_INTEG)
{
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    for (int i = 0; i < N_PULSOS; i++) { pulso_hall(ESPACO_LENTO_TICKS); }

    /* Janela de N amostras: após N + 3 períodos sem pulso, só zeros nela. */
    esperar_ciclos_do_periodo(CONFIG_BIKE_RODA_JANELA_AMOSTRAS + 3, PERIODO_TESTE_MS);
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, s.velocidade_kmh);
}

TEST_CASE("telemetria: uma amostra por ciclo, no periodo configurado", TAG_INTEG)
{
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

TEST_CASE("telemetria: pulsos_total da ultima amostra bate com os pulsos gerados", TAG_INTEG)
{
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

TEST_CASE("o periodo NAO acumula drift mesmo com ciclo que trabalha 30 ms", TAG_INTEG)
{
    iniciar_roda(PERIODO_RAPIDO_MS, hook_trabalho_normal);
    TEST_ASSERT_TRUE_MESSAGE(esperar_ate_ciclos(CICLOS_DRIFT, ESPERA_CICLOS_TETO_MS), "task nao completou os ciclos");

    task_roda_stats_t st;
    ASSERT_ESP_OK(task_roda_stats_obter(&st));
    const int64_t total_us    = st.t_ultimo_us - st.t_primeiro_us;
    const int64_t esperado_us = (int64_t)(st.ciclos - 1U) * PERIODO_RAPIDO_MS * 1000;
    int64_t erro_us = total_us - esperado_us;
    if (erro_us < 0) { erro_us = -erro_us; }

    /* Com vTaskDelay(100) em vez de xTaskDelayUntil, o erro seria ~30 ms por
     * ciclo: depois de 10 ciclos, ~300 ms (15x a tolerância). */
    TEST_ASSERT_TRUE_MESSAGE(erro_us < DRIFT_TOLERANCIA_US, "drift acumulado: o periodo nao esta fixo");
}

TEST_CASE("ciclo mais longo que o periodo: conta atrasos e a task continua", TAG_INTEG)
{
    fixture_silenciar_modulos(ESP_LOG_ERROR);
    iniciar_roda(PERIODO_RAPIDO_MS, hook_trabalho_lento);
    TEST_ASSERT_TRUE(esperar_ate_ciclos(CICLOS_ATRASO, ESPERA_CICLOS_TETO_MS));

    task_roda_stats_t st;
    ASSERT_ESP_OK(task_roda_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.ciclos_atrasados >= 3, "xTaskDelayUntil deveria ter acusado atraso");
    ASSERT_ESP_OK(task_roda_stop());     /* ainda responde: não travou */
}

TEST_CASE("fila de telemetria cheia: descarta, conta e a task continua", TAG_INTEG)
{
    vQueueDelete(g_q_telemetria);
    g_q_telemetria = xQueueCreate(FILA_PEQUENA, AMOSTRA_RODA_ITEM_SIZE);   /* ninguém esvazia */
    TEST_ASSERT_NOT_NULL(g_q_telemetria);
    iniciar_roda(PERIODO_RAPIDO_MS, NULL);
    TEST_ASSERT_TRUE(esperar_ate_ciclos(5, ESPERA_CICLOS_TETO_MS));

    task_roda_stats_t st;
    ASSERT_ESP_OK(task_roda_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.amostras_descartadas >= 2, "esperava amostras descartadas");
    TEST_ASSERT_EQUAL_UINT32(0, st.falhas);
}

TEST_CASE("rajada de pulsos implausivel e descartada", TAG_INTEG)
{
    fixture_silenciar_modulos(ESP_LOG_ERROR);    /* o LOGW de descarte é esperado */
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    iniciar_roda(PERIODO_TESTE_MS, NULL);
    for (int i = 0; i < PULSOS_RAJADA; i++) { pulso_hall(ESPACO_RAPIDO_TICKS); }   /* ~150 km/h */
    esperar_ciclos_do_periodo(2, PERIODO_TESTE_MS);

    task_roda_stats_t st;
    ASSERT_ESP_OK(task_roda_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.leituras_implausiveis >= 1, "a rajada deveria ter sido rejeitada");
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.velocidade_kmh <= VELOCIDADE_MAX_PLAUSIVEL_KMH);
}

TEST_CASE("a pilha da task tem sobra depois de varios ciclos", TAG_INTEG)
{
    iniciar_roda(PERIODO_RAPIDO_MS, NULL);
    TEST_ASSERT_TRUE(esperar_ate_ciclos(5, ESPERA_CICLOS_TETO_MS));
    TEST_ASSERT_TRUE_MESSAGE(task_roda_stack_livre_bytes() >= STACK_MARGEM_MIN_BYTES,
                             "pilha apertada: aumente STACK_RODA_BYTES");
}

/*
 * ============================================================================
 *  O QUE OBSERVAR AO RODAR
 * ============================================================================
 *  1. DESCONECTE o módulo do Hall (GPIO 26) e do freio (GPIO 27). Rode por
 *     tag: [logica] (14), [hw] (9), [integ] (11): 34 testes novos. Rode
 *     também [task_freio] (27) para conferir o refator da fixture.
 *  2. No log do [integ] você vê "task_roda: iniciada (prio 3, periodo 200 ms,
 *     janela 4 amostras, roda 2100 mm)". Nenhum log por ciclo.
 *  3. O teste de rajada mostra "W ... amostra descartada" (esperado).
 *  4. Os testes de temporização levam ~1-2 s cada: é a duração real dos ciclos.
 *
 * ============================================================================
 *  ARMADILHAS COMUNS
 * ============================================================================
 *  1. vTaskDelay em tarefa periódica: o período vira P + tempo de trabalho e
 *     o erro acumula (drift). Use xTaskDelayUntil.
 *  2. Período que não é múltiplo do tick: o arredondamento acumula erro
 *     mesmo com xTaskDelayUntil.
 *  3. Dividir por 500 ms nominais em vez do intervalo medido: velocidade
 *     errada sempre que um ciclo atrasa.
 *  4. Ignorar o retorno do xTaskDelayUntil: um ciclo atrasado passa
 *     despercebido.
 *  5. Ler o contador do Hall e zerá-lo em dois passos: pulsos perdidos.
 *  6. Janela fixa de 500 ms em baixa velocidade: resolução de 15 km/h por
 *     pulso. Quem lê "0, 15, 0, 15" está vendo quantização, não um defeito.
 *  7. Não filtrar amostras implausíveis: um ruído vira "300 km/h" no estado.
 *  8. xQueueSend com portMAX_DELAY na fila da Telemetria: a medição fica
 *     refém da task de menor prioridade.
 *  9. Variável xLastWakeTime não inicializada (ou reinicializada a cada
 *     ciclo): o período deixa de ser fixo.
 * 10. Gancho de teste deixado em produção.
 *
 * ============================================================================
 *  EXERCÍCIO SUGERIDO
 * ============================================================================
 *  Troque xTaskDelayUntil por vTaskDelay(periodo_ticks) em task_roda.c e rode
 *  só o teste "o periodo NAO acumula drift". Anote o erro medido (esperado
 *  ~300 ms) e explique por quê. Depois restaure. Pergunta: no teste do
 *  ciclo mais longo que o período, por que xTaskDelayUntil roda os ciclos
 *  "em rajada" para se recuperar, e por que o intervalo mínimo
 *  (RODA_INTERVALO_MIN_PCT) protege a velocidade nesse caso?
 * ============================================================================
 */