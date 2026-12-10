/*
 * ============================================================================
 *  test_task_freio.c  -  Testes da Task Freio
 * ============================================================================
 *  GRUPOS
 *    [logica]  task_freio_decidir (pura).
 *    [hw]      ciclo de vida da task (start/stop).
 *    [integ]   INTEGRAÇÃO com LOOPBACK: o teste "aperta o freio" acionando o
 *              pino do freio como saída. Usa as peças REAIS: sensors_irq,
 *              bike_state, actuators e a task.
 *              ⚠ DESCONECTE o módulo do freio (GPIO 27) e a carga do relé.
 *  PADRÃO: ARRANGE -> ACT -> ASSERT.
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

#include "actuators.h"
#include "bike_state.h"
#include "sensors_irq.h"
#include "task_freio.h"
#include "tasks_config.h"
#include "tasks_eventos.h"
#include "test_fixture.h"

#define TAG_LOGICA  "[task_freio][logica]"
#define TAG_HW      "[task_freio][hw]"
#define TAG_INTEG   "[task_freio][integ]"

#define ASSERT_ESP(esperado, expressao)                                        \
    do {                                                                       \
        esp_err_t err_assert_ = (expressao);                                   \
        TEST_ASSERT_EQUAL_MESSAGE((esperado), err_assert_,                     \
                                  esp_err_to_name(err_assert_));               \
    } while (0)
#define ASSERT_ESP_OK(expressao)  ASSERT_ESP(ESP_OK, (expressao))

/* Pino do freio e níveis (do menuconfig) */
#define PIN_FREIO   ((gpio_num_t)CONFIG_BIKE_GPIO_FREIO)
#ifdef CONFIG_BIKE_FREIO_ATIVO_ALTO
#define NIVEL_FREIO_ATIVO    1
#define NIVEL_FREIO_OCIOSO   0
#else
#define NIVEL_FREIO_ATIVO    0
#define NIVEL_FREIO_OCIOSO   1
#endif

/* Constantes de teste */
#define VELOCIDADE_BOA_KMH       20.0f   /* bem acima de VELOCIDADE_MIN_REGEN_KMH */
#define ESPERA_ASSENTAR_MS       100     /* maior que a janela do ISR: descarta ruído do isolamento */
#define ESPERA_EVENTO_MS         300     /* teto: ISR + settle + task            */
#define ESPERA_SEM_EVENTO_MS     300     /* quanto esperar para provar que NÃO houve evento */
#define LATENCIA_MAX_MS          120     /* da borda ao evento: settle (30) + folga */
#define PULSOS_RESSALTO_IMPAR    5       /* termina ACIONADO */
#define PULSOS_RESSALTO_PAR      6       /* termina em REPOUSO */
#define STACK_MARGEM_MIN_BYTES   256U
#define FILA_EVENTOS_PEQUENA     1U

static task_freio_cfg_t cfg_padrao(void)
{
    const task_freio_cfg_t c = { .fila_freio_isr = g_q_isr_freio, .fila_eventos = g_q_eventos };
    return c;
}

static void iniciar_task(void)
{
    const task_freio_cfg_t c = cfg_padrao();
    ASSERT_ESP_OK(task_freio_start(&c));
}

static void apertar_freio(void) { ESP_ERROR_CHECK(gpio_set_level(PIN_FREIO, NIVEL_FREIO_ATIVO)); }
static void soltar_freio(void)  { ESP_ERROR_CHECK(gpio_set_level(PIN_FREIO, NIVEL_FREIO_OCIOSO)); }

static bool receber_evento(evento_t *e, int espera_ms)
{
    return xQueueReceive(g_q_eventos, e, pdMS_TO_TICKS(espera_ms)) == pdTRUE;
}

static bool carregador_ligado(void)
{
    bool l = false;
    ESP_ERROR_CHECK(actuators_carregador_esta_ligado(&l));
    return l;
}

/* ============================================================================
 *  [logica] task_freio_decidir
 * ========================================================================== */

TEST_CASE("decidir: freio + velocidade boa + carregador off -> LIGAR", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL(FREIO_ACAO_LIGAR_CARREGADOR, task_freio_decidir(true, false, 20.0f));
}

TEST_CASE("decidir: freio + velocidade boa + carregador on -> NENHUMA", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL(FREIO_ACAO_NENHUMA, task_freio_decidir(true, true, 20.0f));
}

TEST_CASE("decidir: freio + parado + carregador off -> NENHUMA", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL(FREIO_ACAO_NENHUMA, task_freio_decidir(true, false, 0.0f));
}

TEST_CASE("decidir: freio + parado + carregador on -> DESLIGAR", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL(FREIO_ACAO_DESLIGAR_CARREGADOR, task_freio_decidir(true, true, 0.0f));
}

TEST_CASE("decidir: freio solto + carregador on -> DESLIGAR", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL(FREIO_ACAO_DESLIGAR_CARREGADOR, task_freio_decidir(false, true, 20.0f));
}

TEST_CASE("decidir: freio solto + carregador off -> NENHUMA", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL(FREIO_ACAO_NENHUMA, task_freio_decidir(false, false, 20.0f));
}

TEST_CASE("decidir: velocidade exatamente no minimo liga (limite)", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL(FREIO_ACAO_LIGAR_CARREGADOR,
                      task_freio_decidir(true, false, VELOCIDADE_MIN_REGEN_KMH));
    TEST_ASSERT_EQUAL(FREIO_ACAO_NENHUMA,
                      task_freio_decidir(true, false, VELOCIDADE_MIN_REGEN_KMH - 0.01f));
}

TEST_CASE("decidir: velocidade NaN conta como parado", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL(FREIO_ACAO_NENHUMA, task_freio_decidir(true, false, NAN));
    TEST_ASSERT_EQUAL(FREIO_ACAO_DESLIGAR_CARREGADOR, task_freio_decidir(true, true, NAN));
}

/* ============================================================================
 *  [hw] ciclo de vida
 * ========================================================================== */

TEST_CASE("start com cfg NULL retorna INVALID_ARG", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_freio_start(NULL));
}

TEST_CASE("start com fila NULL retorna INVALID_ARG", TAG_HW)
{
    task_freio_cfg_t c = cfg_padrao();
    c.fila_eventos = NULL;
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_freio_start(&c));
    c = cfg_padrao();
    c.fila_freio_isr = NULL;
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_freio_start(&c));
}

TEST_CASE("start duplo retorna INVALID_STATE", TAG_HW)
{
    iniciar_task();
    fixture_silenciar_modulos(ESP_LOG_NONE);
    const task_freio_cfg_t c = cfg_padrao();
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_freio_start(&c));
}

TEST_CASE("stop sem start retorna INVALID_STATE", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_freio_stop());
}

TEST_CASE("start, stop e start de novo funcionam", TAG_HW)
{
    iniciar_task();
    ASSERT_ESP_OK(task_freio_stop());
    iniciar_task();
}

TEST_CASE("stats com ponteiro NULL retorna INVALID_ARG", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_freio_stats_obter(NULL));
}

TEST_CASE("pilha livre vale 0 quando a task nao existe", TAG_HW)
{
    TEST_ASSERT_EQUAL_UINT32(0, task_freio_stack_livre_bytes());
}

/* ============================================================================
 *  [integ] comportamento da task (loopback)
 * ========================================================================== */

TEST_CASE("apertar o freio em movimento liga o carregador", TAG_INTEG)
{
    iniciar_task();
    apertar_freio();

    evento_t e;
    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&e, ESPERA_EVENTO_MS), "task nao reagiu");
    TEST_ASSERT_TRUE(carregador_ligado());
}

TEST_CASE("apertar o freio gera o evento FREIO_ACIONADO", TAG_INTEG)
{
    iniciar_task();
    apertar_freio();

    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_EQUAL(EVT_FREIO_ACIONADO, e.tipo);
}

TEST_CASE("apertar o freio atualiza o bike_state e conta a frenagem", TAG_INTEG)
{
    iniciar_task();
    apertar_freio();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.freio_acionado);
    TEST_ASSERT_TRUE(s.carregador_ligado);
    TEST_ASSERT_EQUAL_UINT32(1, s.contador_frenagens);
}

TEST_CASE("soltar o freio desliga o carregador", TAG_INTEG)
{
    iniciar_task();
    apertar_freio();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_TRUE(carregador_ligado());          /* pré-condição: senão o teste não prova nada */

    soltar_freio();
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_FALSE(carregador_ligado());
}

TEST_CASE("soltar o freio gera o evento FREIO_SOLTO", TAG_INTEG)
{
    iniciar_task();
    apertar_freio();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));

    soltar_freio();
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_EQUAL(EVT_FREIO_SOLTO, e.tipo);
}

TEST_CASE("freio com a bicicleta parada nao liga o carregador, mas registra", TAG_INTEG)
{
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    iniciar_task();
    apertar_freio();

    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_EQUAL(EVT_FREIO_ACIONADO, e.tipo);
    TEST_ASSERT_FALSE(carregador_ligado());
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.freio_acionado);
}

TEST_CASE("velocidade cai abaixo do minimo com freio apertado: carregador desliga", TAG_INTEG)
{
    iniciar_task();
    apertar_freio();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_TRUE(carregador_ligado());

    /* A bicicleta quase parou, sem nenhuma borda no pino: só a reavaliação
     * periódica pode notar. */
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    vTaskDelay(pdMS_TO_TICKS(2U * FREIO_REAVALIAR_MS + 50U));
    TEST_ASSERT_FALSE(carregador_ligado());
}

TEST_CASE("ressaltos que terminam com o freio apertado geram UM evento", TAG_INTEG)
{
    iniciar_task();
    for (int i = 0; i < PULSOS_RESSALTO_IMPAR; i++) {
        ESP_ERROR_CHECK(gpio_set_level(PIN_FREIO, (i % 2 == 0) ? NIVEL_FREIO_ATIVO : NIVEL_FREIO_OCIOSO));
    }
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_EQUAL(EVT_FREIO_ACIONADO, e.tipo);
    TEST_ASSERT_FALSE_MESSAGE(receber_evento(&e, ESPERA_SEM_EVENTO_MS), "evento duplicado por ressalto");
    task_freio_stats_t st;
    ASSERT_ESP_OK(task_freio_stats_obter(&st));
    TEST_ASSERT_EQUAL_UINT32(1, st.frenagens);
}

TEST_CASE("ruido que termina em repouso nao aciona o freio", TAG_INTEG)
{
    iniciar_task();
    for (int i = 0; i < PULSOS_RESSALTO_PAR; i++) {
        ESP_ERROR_CHECK(gpio_set_level(PIN_FREIO, (i % 2 == 0) ? NIVEL_FREIO_ATIVO : NIVEL_FREIO_OCIOSO));
    }
    evento_t e;
    TEST_ASSERT_FALSE_MESSAGE(receber_evento(&e, ESPERA_SEM_EVENTO_MS), "ruido virou frenagem");
    TEST_ASSERT_FALSE(carregador_ligado());
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_EQUAL_UINT32(0, s.contador_frenagens);
}

TEST_CASE("fila de eventos cheia: descarta, conta e a task continua viva", TAG_INTEG)
{
    /* ARRANGE: fila de eventos de 1 posição, que ninguém esvazia. */
    vQueueDelete(g_q_eventos);
    g_q_eventos = xQueueCreate(FILA_EVENTOS_PEQUENA, EVENTO_ITEM_SIZE);
    TEST_ASSERT_NOT_NULL(g_q_eventos);
    fixture_silenciar_modulos(ESP_LOG_ERROR);       /* o LOGW de descarte é esperado aqui */
    iniciar_task();

    apertar_freio();
    vTaskDelay(pdMS_TO_TICKS(ESPERA_EVENTO_MS));    /* evento 1 ocupa a fila */
    soltar_freio();
    vTaskDelay(pdMS_TO_TICKS(ESPERA_EVENTO_MS));    /* evento 2 não cabe */

    task_freio_stats_t st;
    ASSERT_ESP_OK(task_freio_stats_obter(&st));
    TEST_ASSERT_EQUAL_UINT32(1, st.eventos_descartados);
    TEST_ASSERT_FALSE_MESSAGE(carregador_ligado(), "task travou ou nao desligou o carregador");
}

TEST_CASE("latencia da borda ao evento fica abaixo do limite", TAG_INTEG)
{
    iniciar_task();
    const int64_t t0 = esp_timer_get_time();
    apertar_freio();

    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    const int32_t latencia_ms = (int32_t)((e.t_us - t0) / 1000);
    TEST_ASSERT_TRUE_MESSAGE(latencia_ms < LATENCIA_MAX_MS, "reacao lenta demais");
}

TEST_CASE("a pilha da task tem sobra depois de um ciclo completo", TAG_INTEG)
{
    iniciar_task();
    apertar_freio();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    soltar_freio();
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));

    TEST_ASSERT_TRUE_MESSAGE(task_freio_stack_livre_bytes() >= STACK_MARGEM_MIN_BYTES,
                             "pilha apertada: aumente STACK_FREIO_BYTES");
}

/*
 * ============================================================================
 *  O QUE OBSERVAR AO RODAR
 * ============================================================================
 *  1. DESCONECTE o módulo do freio (GPIO 27) e a carga do relé. Rode por tag:
 *     [logica] (8), [hw] (7), [integ] (12): 27 testes.
 *  2. No log do [integ] veja a sequência:
 *        I (...) task_freio: iniciada (prio 4, pilha 3072 bytes, ...)
 *        I (...) actuators: carregador LIGADO
 *        I (...) task_freio: freio ACIONADO (20.0 km/h, carregador ligado)
 *        I (...) actuators: carregador desligado
 *        I (...) task_freio: freio solto
 *     O relé liga ANTES do evento ser enviado.
 *  3. O teste da fila cheia mostra um "W ... fila de eventos cheia" (esperado;
 *     está silenciado, mas é o comportamento sob teste).
 *  4. Se a latência estourar, é tick lento ou outra task de prioridade
 *     maior ocupando a CPU: veja FREIO_ASSENTAR_MS e as prioridades.
 *
 * ============================================================================
 *  ARMADILHAS COMUNS
 * ============================================================================
 *  1. Task Freio lendo o pino num laço sem bloquear (busy-wait): a IDLE
 *     nunca roda e o watchdog dispara.
 *  2. Confiar no nível da ISR em vez de reler o pino depois do assentamento.
 *  3. xQueueSend com portMAX_DELAY para a fila da Assistência: o freio
 *     trava atrás de uma task de prioridade menor.
 *  4. Apagar a task de fora (vTaskDelete(handle)) enquanto ela segura um
 *     mutex: ele fica preso para sempre.
 *  5. Reutilizar o TCB/pilha estáticos logo depois de apagar a task, sem
 *     deixar a IDLE limpá-los.
 *  6. pdMS_TO_TICKS(25) virar 20 ms (arredonda para baixo): a espera fica
 *     menor que a janela do contato.
 *  7. A Freio acionar o motor: viola o "dono único" e cria disputa com a
 *     Assistência.
 *  8. Esvaziar a fila DEPOIS de reler o pino: um evento que chega no meio
 *     é perdido. O reset vem antes.
 *  9. Pilha pequena demais: ESP_LOGI consome ~1 KB. Meça com o
 *     high-water mark, não adivinhe.
 *
 * ============================================================================
 *  EXERCÍCIO SUGERIDO
 * ============================================================================
 *  Histerese de velocidade: hoje o carregador liga em >= 5 km/h e desliga
 *  em < 5 km/h; oscilando em torno de 5 km/h o relé bate sem parar. Mude
 *  task_freio_decidir para ligar em >= 6 e desligar só em < 4 km/h.
 *  Escreva ANTES os testes puros (liga em 6, não desliga em 5, desliga em
 *  3.9). Pergunta: por que a função precisa de um parâmetro extra, e o que
 *  isso diz sobre ela continuar "pura"?
 * ============================================================================
 */