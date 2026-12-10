/*
 * ============================================================================
 *  test_task_assistencia.c  -  Testes da Task Assistência
 * ============================================================================
 *  GRUPOS
 *    [logica]  assistencia_decidir: UM teste por linha da tabela de regras.
 *    [hw]      ciclo de vida (start/stop) e estado seguro.
 *    [integ]   com a task real. O botão é acionado por LOOPBACK (GPIO 25);
 *              freio, inclinação, carregador e velocidade vêm do bike_state;
 *              a temperatura vem de um leitor FALSO (injeção de dependência).
 *              ⚠ DESCONECTE o botão (GPIO 25) e qualquer carga no motor/relé.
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
#include "esp_timer.h"
#include "unity.h"

#include "actuators.h"
#include "bike_state.h"
#include "sensors_irq.h"
#include "task_assistencia.h"
#include "tasks_config.h"
#include "tasks_eventos.h"
#include "test_fixture.h"

#define TAG_LOGICA  "[task_assistencia][logica]"
#define TAG_HW      "[task_assistencia][hw]"
#define TAG_INTEG   "[task_assistencia][integ]"

#define ASSERT_ESP(esperado, expressao)                                        \
    do {                                                                       \
        esp_err_t err_assert_ = (expressao);                                   \
        TEST_ASSERT_EQUAL_MESSAGE((esperado), err_assert_,                     \
                                  esp_err_to_name(err_assert_));               \
    } while (0)
#define ASSERT_ESP_OK(expressao)  ASSERT_ESP(ESP_OK, (expressao))

/* ---------------------------- constantes de teste --------------------------- */
#define PIN_BOTAO   ((gpio_num_t)CONFIG_BIKE_GPIO_BOTAO_ASSIST)
#define PIN_ALERTA  ((gpio_num_t)CONFIG_BIKE_GPIO_ALERTA)
#ifdef CONFIG_BIKE_BOTAO_ATIVO_ALTO
#define NIVEL_BOTAO_ATIVO   1
#define NIVEL_BOTAO_OCIOSO  0
#else
#define NIVEL_BOTAO_ATIVO   0
#define NIVEL_BOTAO_OCIOSO  1
#endif

#define PERIODO_MS        ASSIST_PERIODO_MS
#define DUTY_ALVO         CONFIG_BIKE_ASSIST_DUTY_ALVO_PCT
#define PASSO_SUBIDA      CONFIG_BIKE_ASSIST_PASSO_SUBIDA_PCT
#define PASSO_DESCIDA     CONFIG_BIKE_ASSIST_PASSO_DESCIDA_PCT
/* Tempo para chegar ao alvo: debounce (2 ciclos) + passos da rampa + folga. */
#define ESPERA_ALVO_MS    ((((DUTY_ALVO + PASSO_SUBIDA - 1) / PASSO_SUBIDA) + 6) * PERIODO_MS)
#define ESPERA_CORTE_MS   (3 * PERIODO_MS)          /* corte: até 2 ciclos + folga */
#define ESPERA_CICLOS(n)  ((n) * PERIODO_MS + PERIODO_MS / 2)
#define RUIDO_BOTAO_MS    30                        /* < 1 período: cobre no máx. 1 amostra */
#define PERIODO_LONGO_MS  1000
#define ESPERA_EVENTO_MS  150
#define JANELA_CICLOS_MS  1050
#define CICLOS_MIN        19
#define CICLOS_MAX        21
#define N_EVENTOS         3
#define TEMP_ALTA_C       75.0f
#define TEMP_NORMAL_C     30.0f
#define TEMP_PUBLICADA_C  42.5f
#define VEL_ALTA_KMH      30.0f
#define STACK_MARGEM_MIN_BYTES 256U

#ifndef CONFIG_BIKE_TEMP_PROTECAO
#define EXIGE_PROTECAO() TEST_IGNORE_MESSAGE("requer BIKE_TEMP_PROTECAO=y")
#else
#define EXIGE_PROTECAO() ((void)0)
#endif

/* ----------------------- leitor de temperatura FALSO ------------------------ *
 * Injeção de dependência: a task chama esta função no lugar do ADC. O teste é o
 * único escritor e a task o único leitor; variáveis de 32 bits são atômicas
 * neste CPU (só em TESTE; código de produção usaria portMUX). */
static volatile float     s_temp_fake = TEMP_NORMAL_C;
static volatile esp_err_t s_temp_erro = ESP_OK;

static esp_err_t leitor_fake(float *celsius)
{
    if (s_temp_erro != ESP_OK) { return s_temp_erro; }
    *celsius = s_temp_fake;
    return ESP_OK;
}

/* ------------------------------- auxiliares --------------------------------- */
static void iniciar_cfg(uint32_t periodo_ms, uint32_t temp_periodo_ms)
{
    const task_assistencia_cfg_t c = {
        .fila_eventos = g_q_eventos, .fila_botao = g_q_isr_botao,
        .periodo_ms = periodo_ms, .leitor_temperatura = leitor_fake,
        .temp_periodo_ms = temp_periodo_ms,
    };
    ASSERT_ESP_OK(task_assistencia_start(&c));
}

static void iniciar(void)
{
    s_temp_fake = TEMP_NORMAL_C;
    s_temp_erro = ESP_OK;
    iniciar_cfg(0, PERIODO_MS);              /* lê a temperatura a CADA ciclo nos testes */
}

static void apertar_botao(void) { ESP_ERROR_CHECK(gpio_set_level(PIN_BOTAO, NIVEL_BOTAO_ATIVO)); }
static void soltar_botao(void)  { ESP_ERROR_CHECK(gpio_set_level(PIN_BOTAO, NIVEL_BOTAO_OCIOSO)); }

static uint8_t motor(void)
{
    uint8_t d = 0;
    ESP_ERROR_CHECK(actuators_motor_get_duty_pct(&d));
    return d;
}

static int alerta(void) { return gpio_get_level(PIN_ALERTA); }

static void esperar_ms(int ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

/* Espera (bloqueando em passos de 20 ms) até o motor chegar a 'alvo'. */
static bool esperar_motor(uint8_t alvo, int teto_ms)
{
    for (int t = 0; t < teto_ms; t += 20) {
        if (motor() == alvo) { return true; }
        esperar_ms(20);
    }
    return motor() == alvo;
}

/* Arranjo comum: assistência ativa no duty alvo. */
static void assistir_ate_alvo(void)
{
    iniciar();
    apertar_botao();
    TEST_ASSERT_TRUE_MESSAGE(esperar_motor(DUTY_ALVO, ESPERA_ALVO_MS), "motor nao chegou ao alvo");
}

/* ---------------------- entradas/params para a lógica pura ------------------ */
static assist_params_t params_teste(bool protecao)
{
    const assist_params_t p = {
        .duty_alvo_pct = 60, .passo_subida_pct = 5, .passo_descida_pct = 10,
        .vel_limite_kmh = 25.0f, .vel_histerese_kmh = 2.0f,
        .protecao_termica = protecao, .temp_limite_c = 70.0f, .temp_retomada_c = 60.0f,
    };
    return p;
}

/* Entrada "tudo normal, botão apertado". */
static assist_entrada_t entrada_ok(void)
{
    const assist_entrada_t e = {
        .estado_valido = true, .botao = true, .freio = false, .inclinada = false,
        .carregador = false, .velocidade_kmh = 10.0f, .temp_valida = true, .temp_c = 30.0f,
    };
    return e;
}

/* Memória já rearmada (para testar as outras regras sem o rearme do boot). */
static assist_memoria_t mem_rearmada(void)
{
    assist_memoria_t m;
    assistencia_memoria_init(&m);
    m.rearme_pendente = false;
    return m;
}

/* ============================================================================
 *  [logica] uma regra por teste
 * ========================================================================== */

TEST_CASE("memoria inicial: rearme pendente, sem bloqueios", TAG_LOGICA)
{
    assist_memoria_t m;
    assistencia_memoria_init(&m);
    TEST_ASSERT_TRUE(m.rearme_pendente);
    TEST_ASSERT_FALSE(m.termico_bloqueado);
    TEST_ASSERT_FALSE(m.vel_bloqueada);
}

TEST_CASE("boot com o botao apertado NAO liga o motor (rearme)", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m;
    assistencia_memoria_init(&m);
    const assist_entrada_t e = entrada_ok();      /* botão apertado */
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MODO_CORTE, s.modo);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_REARME, s.motivo);
    TEST_ASSERT_EQUAL_UINT8(0, s.duty_alvo_pct);
}

TEST_CASE("soltar o botao libera o rearme", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m;
    assistencia_memoria_init(&m);
    assist_entrada_t e = entrada_ok();
    e.botao = false;
    (void)assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_FALSE(m.rearme_pendente);
}

TEST_CASE("regra 1: estado indisponivel corta", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.estado_valido = false;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MODO_CORTE, s.modo);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_ESTADO_INDISPONIVEL, s.motivo);
}

TEST_CASE("regra 2: freio acionado corta", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.freio = true;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MODO_CORTE, s.modo);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_FREIO, s.motivo);
    TEST_ASSERT_EQUAL_UINT8(0, s.duty_alvo_pct);
}

TEST_CASE("regra 3: inclinacao com o botao apertado corta e alerta", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.inclinada = true;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MODO_CORTE, s.modo);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_INCLINACAO, s.motivo);
    TEST_ASSERT_TRUE(s.alerta);
}

TEST_CASE("regra 3: inclinacao sem o botao corta, mas sem alerta", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.inclinada = true;
    e.botao = false;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_INCLINACAO, s.motivo);
    TEST_ASSERT_FALSE(s.alerta);
}

TEST_CASE("regra 4: carregador ligado corta (nunca motor e carregador juntos)", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.carregador = true;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MODO_CORTE, s.modo);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_CARREGADOR, s.motivo);
}

TEST_CASE("regra 5: temperatura no limite exato corta e alerta", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.temp_c = 70.0f;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MODO_CORTE, s.modo);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_TEMPERATURA, s.motivo);
    TEST_ASSERT_TRUE(s.alerta);
}

TEST_CASE("regra 5: entre a retomada e o limite o bloqueio PERMANECE (histerese)", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.temp_c = 75.0f;
    (void)assistencia_decidir(&e, &m, &p);       /* bloqueia */
    e.temp_c = 65.0f;                            /* abaixo do limite, acima da retomada */
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_TEMPERATURA, s.motivo);
}

TEST_CASE("regra 5: na temperatura de retomada o bloqueio termico cai", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.temp_c = 75.0f;
    (void)assistencia_decidir(&e, &m, &p);
    e.temp_c = 60.0f;
    (void)assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_FALSE(m.termico_bloqueado);
}

TEST_CASE("regra 5: com a protecao desligada a temperatura alta e ignorada", TAG_LOGICA)
{
    const assist_params_t p = params_teste(false);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.temp_c = 120.0f;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_ASSISTINDO, s.motivo);
}

TEST_CASE("regra 6: temperatura invalida corta e alerta", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.temp_valida = false;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MODO_CORTE, s.modo);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_TEMP_INVALIDA, s.motivo);
    TEST_ASSERT_TRUE(s.alerta);
}

TEST_CASE("regra 6: temperatura NaN conta como invalida", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.temp_c = NAN;                              /* temp_valida continua true */
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_TEMP_INVALIDA, s.motivo);
}

TEST_CASE("regra 6: com a protecao desligada a temperatura invalida e ignorada", TAG_LOGICA)
{
    const assist_params_t p = params_teste(false);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.temp_valida = false;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_ASSISTINDO, s.motivo);
}

TEST_CASE("regra 7: depois de um bloqueio, o botao ainda apertado nao religa", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();

    e.freio = true;
    (void)assistencia_decidir(&e, &m, &p);               /* bloqueio */
    e.freio = false;                                     /* a condição some, o botão segue apertado */
    assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_REARME, s.motivo);
    TEST_ASSERT_EQUAL(ASSIST_MODO_CORTE, s.modo);

    e.botao = false;                                     /* solta */
    s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_BOTAO_SOLTO, s.motivo);

    e.botao = true;                                      /* aperta de novo */
    s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_ASSISTINDO, s.motivo);
}

TEST_CASE("regra 8: velocidade no limite reduz a assistencia em rampa", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.velocidade_kmh = 25.0f;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MODO_RAMPA, s.modo);        /* RAMPA, não corte */
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_VELOCIDADE, s.motivo);
    TEST_ASSERT_EQUAL_UINT8(0, s.duty_alvo_pct);
}

TEST_CASE("regra 8: entre o limite e a histerese o bloqueio de velocidade permanece", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.velocidade_kmh = 26.0f;
    (void)assistencia_decidir(&e, &m, &p);
    e.velocidade_kmh = 24.0f;                            /* > 25 - 2 */
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_VELOCIDADE, s.motivo);
}

TEST_CASE("regra 8: em (limite - histerese) a assistencia volta", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.velocidade_kmh = 26.0f;
    (void)assistencia_decidir(&e, &m, &p);
    e.velocidade_kmh = 23.0f;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_ASSISTINDO, s.motivo);
}

TEST_CASE("regra 8: velocidade NaN bloqueia (falha para o lado seguro)", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.velocidade_kmh = NAN;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_VELOCIDADE, s.motivo);
    TEST_ASSERT_EQUAL_UINT8(0, s.duty_alvo_pct);
}

TEST_CASE("regra 9: botao apertado sem bloqueio vai ao duty alvo em rampa", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    const assist_entrada_t e = entrada_ok();
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MODO_RAMPA, s.modo);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_ASSISTINDO, s.motivo);
    TEST_ASSERT_EQUAL_UINT8(60, s.duty_alvo_pct);
    TEST_ASSERT_FALSE(s.alerta);
}

TEST_CASE("regra 10: botao solto leva o alvo a zero em rampa", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.botao = false;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MODO_RAMPA, s.modo);        /* descida em rampa */
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_BOTAO_SOLTO, s.motivo);
    TEST_ASSERT_EQUAL_UINT8(0, s.duty_alvo_pct);
}

TEST_CASE("prioridade: freio vence inclinacao, temperatura e carregador", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    assist_entrada_t e = entrada_ok();
    e.freio = true; e.inclinada = true; e.carregador = true; e.temp_c = 90.0f;
    const assist_saida_t s = assistencia_decidir(&e, &m, &p);
    TEST_ASSERT_EQUAL(ASSIST_MOTIVO_FREIO, s.motivo);
}

TEST_CASE("ponteiros NULL cortam (falha para o lado seguro)", TAG_LOGICA)
{
    const assist_params_t p = params_teste(true);
    assist_memoria_t m = mem_rearmada();
    const assist_entrada_t e = entrada_ok();
    TEST_ASSERT_EQUAL(ASSIST_MODO_CORTE, assistencia_decidir(NULL, &m, &p).modo);
    TEST_ASSERT_EQUAL(ASSIST_MODO_CORTE, assistencia_decidir(&e, NULL, &p).modo);
    TEST_ASSERT_EQUAL(ASSIST_MODO_CORTE, assistencia_decidir(&e, &m, NULL).modo);
}

TEST_CASE("todo motivo tem um texto", TAG_LOGICA)
{
    for (int i = 1; i < (int)ASSIST_MOTIVO_TOTAL; i++) {
        const char *t = assistencia_motivo_str((assist_motivo_t)i);
        TEST_ASSERT_NOT_NULL(t);
        TEST_ASSERT_TRUE(t[0] != '\0');
        TEST_ASSERT_TRUE_MESSAGE(t[0] != 'n' || t[1] != 'e' || t[2] != 'n', "motivo sem texto proprio");
    }
}

/* ============================================================================
 *  [hw] ciclo de vida e estado seguro
 * ========================================================================== */

TEST_CASE("start com cfg NULL retorna INVALID_ARG", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_assistencia_start(NULL));
}

TEST_CASE("start com fila de eventos NULL retorna INVALID_ARG", TAG_HW)
{
    const task_assistencia_cfg_t c = { .fila_eventos = NULL, .fila_botao = g_q_isr_botao };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_assistencia_start(&c));
}

TEST_CASE("start com fila do botao NULL retorna INVALID_ARG", TAG_HW)
{
    const task_assistencia_cfg_t c = { .fila_eventos = g_q_eventos, .fila_botao = NULL };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_assistencia_start(&c));
}

TEST_CASE("start com periodo abaixo do minimo retorna INVALID_ARG", TAG_HW)
{
    const task_assistencia_cfg_t c = { .fila_eventos = g_q_eventos, .fila_botao = g_q_isr_botao,
                                       .periodo_ms = ASSIST_PERIODO_MIN_MS - portTICK_PERIOD_MS };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_assistencia_start(&c));
}

TEST_CASE("start com periodo nao multiplo do tick retorna INVALID_ARG", TAG_HW)
{
    const task_assistencia_cfg_t c = { .fila_eventos = g_q_eventos, .fila_botao = g_q_isr_botao,
                                       .periodo_ms = 55 };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_assistencia_start(&c));
}

TEST_CASE("start com periodo de temperatura nao multiplo do ciclo retorna INVALID_ARG", TAG_HW)
{
    const task_assistencia_cfg_t c = { .fila_eventos = g_q_eventos, .fila_botao = g_q_isr_botao,
                                       .periodo_ms = 50, .temp_periodo_ms = 75 };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_assistencia_start(&c));
}

TEST_CASE("start duplo retorna INVALID_STATE", TAG_HW)
{
    iniciar();
    fixture_silenciar_modulos(ESP_LOG_NONE);
    const task_assistencia_cfg_t c = { .fila_eventos = g_q_eventos, .fila_botao = g_q_isr_botao };
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_assistencia_start(&c));
}

TEST_CASE("stop sem start retorna INVALID_STATE", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_assistencia_stop());
}

TEST_CASE("start, stop e start de novo funcionam", TAG_HW)
{
    iniciar();
    ASSERT_ESP_OK(task_assistencia_stop());
    iniciar();
}

TEST_CASE("start leva o motor ao estado seguro (zero)", TAG_HW)
{
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(40));     /* motor "sujo" antes do start */
    iniciar();
    TEST_ASSERT_EQUAL_UINT8(0, motor());
}

TEST_CASE("stop deixa motor, alerta e estado desligados", TAG_HW)
{
    assistir_ate_alvo();
    ASSERT_ESP_OK(task_assistencia_stop());
    TEST_ASSERT_EQUAL_UINT8(0, motor());
    TEST_ASSERT_EQUAL_INT(0, alerta());
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FALSE(s.assistencia_ativa);
    TEST_ASSERT_EQUAL_UINT8(0, s.motor_duty_pct);
}

TEST_CASE("start sem o actuators inicializado falha e nao cria a task", TAG_HW)
{
    fixture_silenciar_modulos(ESP_LOG_NONE);
    ASSERT_ESP_OK(actuators_deinit());
    const task_assistencia_cfg_t c = { .fila_eventos = g_q_eventos, .fila_botao = g_q_isr_botao };
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_assistencia_start(&c));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_assistencia_stop());    /* nada rodando */
}

TEST_CASE("stats com ponteiro NULL retorna INVALID_ARG", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_assistencia_stats_obter(NULL));
}

TEST_CASE("pilha livre vale 0 quando a task nao existe", TAG_HW)
{
    TEST_ASSERT_EQUAL_UINT32(0, task_assistencia_stack_livre_bytes());
}

/* ============================================================================
 *  [integ] comportamento com a task real
 * ========================================================================== */

TEST_CASE("sem apertar o botao o motor fica parado", TAG_INTEG)
{
    iniciar();
    esperar_ms(ESPERA_CICLOS(6));
    TEST_ASSERT_EQUAL_UINT8(0, motor());
}

TEST_CASE("apertar o botao sobe o motor em RAMPA (nao salta ao alvo)", TAG_INTEG)
{
    if (DUTY_ALVO <= 3 * PASSO_SUBIDA) {
        TEST_IGNORE_MESSAGE("alvo pequeno demais para observar a rampa");
    }
    iniciar();
    apertar_botao();
    esperar_ms(ESPERA_CICLOS(5));                         /* debounce + 3 passos */
    const uint8_t d = motor();
    TEST_ASSERT_TRUE_MESSAGE(d > 0, "motor nao comecou a subir");
    TEST_ASSERT_TRUE_MESSAGE(d < DUTY_ALVO, "motor saltou direto ao alvo (sem rampa)");
}

TEST_CASE("manter o botao leva o motor ao alvo e publica no bike_state", TAG_INTEG)
{
    assistir_ate_alvo();
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.assistencia_ativa);
    TEST_ASSERT_TRUE(s.assistencia_solicitada);
    TEST_ASSERT_EQUAL_UINT8(DUTY_ALVO, s.motor_duty_pct);
}

TEST_CASE("soltar o botao desce o motor em RAMPA ate zero", TAG_INTEG)
{
    if (DUTY_ALVO <= 3 * PASSO_DESCIDA) {
        TEST_IGNORE_MESSAGE("alvo pequeno demais para observar a rampa");
    }
    assistir_ate_alvo();
    soltar_botao();
    esperar_ms(ESPERA_CICLOS(4));                         /* debounce + ~2 passos */
    const uint8_t meio = motor();
    TEST_ASSERT_TRUE_MESSAGE(meio > 0 && meio < DUTY_ALVO, "deveria estar descendo em rampa");
    TEST_ASSERT_TRUE(esperar_motor(0, ESPERA_ALVO_MS));
}

TEST_CASE("freio acionado corta o motor SEM rampa", TAG_INTEG)
{
    assistir_ate_alvo();
    ASSERT_ESP_OK(bike_state_set_freio(true, false));
    esperar_ms(ESPERA_CORTE_MS);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, motor(), "o corte deveria ser imediato, nao em rampa");
}

TEST_CASE("um evento acorda a task antes do ciclo periodico", TAG_INTEG)
{
    s_temp_fake = TEMP_NORMAL_C;
    s_temp_erro = ESP_OK;
    iniciar_cfg(PERIODO_LONGO_MS, PERIODO_LONGO_MS);      /* 1º ciclo só em 1 s */
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(DUTY_ALVO));   /* arranja o motor ligado */
    ASSERT_ESP_OK(bike_state_set_freio(true, false));
    const evento_t e = { .tipo = EVT_FREIO_ACIONADO, .t_us = esp_timer_get_time() };
    TEST_ASSERT_TRUE(xQueueSend(g_q_eventos, &e, 0) == pdTRUE);

    esperar_ms(ESPERA_EVENTO_MS);                         /* bem antes de 1000 ms */
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, motor(), "o evento nao acordou a task");
}

TEST_CASE("inclinacao perigosa com o botao apertado corta e liga o alerta", TAG_INTEG)
{
    assistir_ate_alvo();
    ASSERT_ESP_OK(bike_state_set_inclinada(true));
    esperar_ms(ESPERA_CORTE_MS);
    TEST_ASSERT_EQUAL_UINT8(0, motor());
    TEST_ASSERT_EQUAL_INT(1, alerta());
}

TEST_CASE("inclinacao perigosa sem o botao nao liga o alerta", TAG_INTEG)
{
    iniciar();
    ASSERT_ESP_OK(bike_state_set_inclinada(true));
    esperar_ms(ESPERA_CICLOS(4));
    TEST_ASSERT_EQUAL_INT(0, alerta());
}

TEST_CASE("carregador ligado corta o motor", TAG_INTEG)
{
    assistir_ate_alvo();
    ASSERT_ESP_OK(bike_state_set_freio(false, true));
    esperar_ms(ESPERA_CORTE_MS);
    TEST_ASSERT_EQUAL_UINT8(0, motor());
}

TEST_CASE("temperatura alta corta o motor e liga o alerta", TAG_INTEG)
{
    EXIGE_PROTECAO();
    assistir_ate_alvo();
    s_temp_fake = TEMP_ALTA_C;
    esperar_ms(ESPERA_CORTE_MS);
    TEST_ASSERT_EQUAL_UINT8(0, motor());
    TEST_ASSERT_EQUAL_INT(1, alerta());
}

TEST_CASE("depois do bloqueio termico o botao apertado nao religa; so soltando e apertando", TAG_INTEG)
{
    EXIGE_PROTECAO();
    assistir_ate_alvo();
    s_temp_fake = TEMP_ALTA_C;
    TEST_ASSERT_TRUE(esperar_motor(0, ESPERA_CORTE_MS * 2));

    s_temp_fake = 50.0f;                                  /* abaixo da retomada */
    esperar_ms(ESPERA_CICLOS(8));
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, motor(), "religou sozinho com o botao ainda apertado");

    soltar_botao();
    esperar_ms(ESPERA_CICLOS(5));
    apertar_botao();
    TEST_ASSERT_TRUE_MESSAGE(esperar_motor(DUTY_ALVO, ESPERA_ALVO_MS), "nao religou apos soltar e apertar");
}

TEST_CASE("sensor de temperatura com defeito bloqueia o motor e alerta", TAG_INTEG)
{
    EXIGE_PROTECAO();
    s_temp_fake = TEMP_NORMAL_C;
    s_temp_erro = ESP_ERR_INVALID_RESPONSE;               /* sensor solto */
    iniciar_cfg(0, PERIODO_MS);
    apertar_botao();
    esperar_ms(ESPERA_ALVO_MS);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, motor(), "motor ligou sem leitura de temperatura");
    TEST_ASSERT_EQUAL_INT(1, alerta());
}

TEST_CASE("velocidade acima do limite reduz a assistencia em RAMPA ate zero", TAG_INTEG)
{
    if (DUTY_ALVO <= 3 * PASSO_DESCIDA) {
        TEST_IGNORE_MESSAGE("alvo pequeno demais para observar a rampa");
    }
    assistir_ate_alvo();
    ASSERT_ESP_OK(bike_state_set_velocidade(VEL_ALTA_KMH, 0));
    esperar_ms(ESPERA_CICLOS(2));
    const uint8_t meio = motor();
    TEST_ASSERT_TRUE_MESSAGE(meio > 0 && meio < DUTY_ALVO, "deveria estar descendo em rampa");
    TEST_ASSERT_TRUE(esperar_motor(0, ESPERA_ALVO_MS));
}

TEST_CASE("toque curto no botao (menos de uma amostra confirmada) e ignorado", TAG_INTEG)
{
    iniciar();
    apertar_botao();
    esperar_ms(RUIDO_BOTAO_MS);
    soltar_botao();
    esperar_ms(ESPERA_CICLOS(8));
    TEST_ASSERT_EQUAL_UINT8(0, motor());
}

TEST_CASE("a fila do botao e esvaziada e os eventos sao contados", TAG_INTEG)
{
    iniciar();
    apertar_botao();
    esperar_ms(RUIDO_BOTAO_MS * 2);                       /* > janela de debounce da ISR */
    soltar_botao();
    esperar_ms(ESPERA_CICLOS(4));

    TEST_ASSERT_EQUAL_UINT(0, uxQueueMessagesWaiting(g_q_isr_botao));
    task_assistencia_stats_t st;
    ASSERT_ESP_OK(task_assistencia_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.eventos_botao >= 1, "eventos do botao nao foram contados");
}

TEST_CASE("eventos de Freio e Inclinacao sao consumidos e contados", TAG_INTEG)
{
    iniciar();
    for (int i = 0; i < N_EVENTOS; i++) {
        const evento_t e = { .tipo = EVT_FREIO_SOLTO, .t_us = esp_timer_get_time() };
        TEST_ASSERT_TRUE(xQueueSend(g_q_eventos, &e, 0) == pdTRUE);
    }
    esperar_ms(ESPERA_CICLOS(3));
    task_assistencia_stats_t st;
    ASSERT_ESP_OK(task_assistencia_stats_obter(&st));
    TEST_ASSERT_EQUAL_UINT32(N_EVENTOS, st.eventos_recebidos);
    TEST_ASSERT_EQUAL_UINT(0, uxQueueMessagesWaiting(g_q_eventos));
}

TEST_CASE("o ciclo periodico e respeitado (sem acumular erro)", TAG_INTEG)
{
    iniciar();
    esperar_ms(JANELA_CICLOS_MS);
    task_assistencia_stats_t st;
    ASSERT_ESP_OK(task_assistencia_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.ciclos >= CICLOS_MIN && st.ciclos <= CICLOS_MAX,
                             "numero de ciclos periodicos fora do esperado");
}

TEST_CASE("a temperatura lida e publicada no bike_state", TAG_INTEG)
{
    s_temp_fake = TEMP_PUBLICADA_C;
    s_temp_erro = ESP_OK;
    iniciar_cfg(0, PERIODO_MS);
    esperar_ms(ESPERA_CICLOS(3));
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, TEMP_PUBLICADA_C, s.temperatura_c);
}

TEST_CASE("a pilha da task tem sobra depois de varios cenarios", TAG_INTEG)
{
    assistir_ate_alvo();
    ASSERT_ESP_OK(bike_state_set_freio(true, false));
    esperar_ms(ESPERA_CORTE_MS);
    TEST_ASSERT_TRUE_MESSAGE(task_assistencia_stack_livre_bytes() >= STACK_MARGEM_MIN_BYTES,
                             "pilha apertada: aumente STACK_ASSISTENCIA_BYTES");
}

/*
 * ============================================================================
 *  O QUE OBSERVAR AO RODAR
 * ============================================================================
 *  1. DESCONECTE o botão (GPIO 25) e qualquer carga do motor/relé. Rode por
 *     tag: [task_assistencia][logica] (25), [hw] (14), [integ] (19):
 *     58 testes novos. Depois as outras tags do tasks (Freio, Roda,
 *     Inclinação) para conferir a fixture alterada. Total do app: 143.
 *  2. No log do [integ] veja a HISTÓRIA do motor, uma linha por mudança de
 *     motivo:
 *        I task_assistencia: aguardando soltar o botao (motor 0%)   <- rearme do boot
 *        I task_assistencia: botao solto (motor 0%)
 *        I task_assistencia: assistindo (motor 5%)
 *        I task_assistencia: freio (motor 0%)                       <- corte, sem rampa
 *  3. Com BIKE_TEMP_PROTECAO=n os testes que dependem dela são ignorados
 *     ("IGNORED"): é esperado na bancada sem termistor.
 *
 * ============================================================================
 *  ARMADILHAS COMUNS
 * ============================================================================
 *  1. Aplicar a rampa também nos cortes de segurança: o motor demora a parar.
 *  2. Avançar a rampa a cada despertar (inclusive por evento): a rampa fica
 *     mais rápida quanto mais eventos chegarem. A taxa deve ser por TEMPO.
 *  3. Confiar numa cópia local do duty em vez do valor real do atuador.
 *  4. Sem rearme: sumir uma condição de bloqueio com o dedo no botão faz o
 *     motor disparar sozinho.
 *  5. Tratar NaN (velocidade ou temperatura) como "tudo bem": qualquer
 *     comparação com NaN é falsa, então um "if (v > limite)" nunca bloqueia.
 *  6. Sem histerese: a temperatura oscilando em volta do limite liga e
 *     desliga o motor sem parar.
 *  7. Bloquear a task esperando a fila do botão ou da telemetria: os cortes
 *     de segurança ficariam atrasados.
 *  8. Esquecer o estado seguro no start/stop: o motor herda o duty de antes.
 *  9. Ler o sensor de temperatura a cada ciclo de 50 ms sem necessidade:
 *     desperdício de ADC. A temperatura muda em segundos.
 * 10. Testar a proteção térmica só com o sensor real: sem injeção de
 *     dependência o teste depende de aquecer o sensor.
 *
 * ============================================================================
 *  EXERCÍCIO SUGERIDO
 * ============================================================================
 *  Troque o botão momentâneo por liga/desliga (toggle): um toque liga a
 *  assistência, outro desliga. Escreva ANTES os testes puros: "toque liga",
 *  "segundo toque desliga", "um bloqueio desliga e exige novo toque". Dica:
 *  assistencia_decidir precisa de uma memória nova (assistência "armada") e de
 *  detecção de BORDA do botão (subida), não de nível. Pergunta: por que, no
 *  modo toggle, uma condição de bloqueio PRECISA desarmar a assistência, e que
 *  risco existiria se ela só pausasse o motor?
 * ============================================================================
 */