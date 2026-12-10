/*
 * ============================================================================
 *  test_task_freio.c  -  Testes da Task Freio (task_freio.c)
 * ============================================================================
 *
 *  OBJETIVO DO GRUPO
 *    Verificar a função pura de decisão do carregador (`task_freio_decidir`),
 *    o ciclo de vida da task (argumentos e estado inválidos, reinício) e, com
 *    as peças reais (sensors_irq, bike_state, actuators e a task), a reação a
 *    bordas reais no pino do freio: relé, eventos, contagem de frenagens,
 *    rejeição de ressaltos, descarte contado com a fila cheia, latência e
 *    margem de pilha. Estrutura Arrange-Act-Assert.
 *
 *  TAGS
 *    `[task_freio][logica]` (macro `TAG_LOGICA`): `task_freio_decidir`.
 *    `[task_freio][hw]` (macro `TAG_HW`): ciclo de vida (start/stop, stats,
 *        pilha).
 *    `[task_freio][integ]` (macro `TAG_INTEG`): integração com laço de
 *        retorno (*loopback*): o teste aciona o pino do freio configurado
 *        como entrada e saída, e a ISR é disparada de fato.
 *
 *  PRECONDIÇÕES DE HARDWARE
 *    - `[logica]`: apenas a placa ESP32.
 *    - `[hw]` e `[integ]`: desconectar os módulos dos GPIO 25, 26, 27 e 33
 *      (valores padrão do menuconfig), colocados em laço de retorno pela
 *      fixture, e a carga do relé.
 *
 *  FIXTURE
 *    `setUp` e `tearDown` estão em test_fixture.c (filas, bike_state a
 *    20 km/h, actuators, sensors, sensors_irq e pinos em repouso). Cada teste
 *    inicia a Task Freio com `iniciar_task`; a desmontagem a encerra.
 *
 *  O QUE CADA TEST_CASE VERIFICA (27 casos: 8 `[logica]`, 7 `[hw]`, 12 `[integ]`)
 *    [logica] tabela de decisão
 *      "decidir: freio + velocidade boa + carregador off -> LIGAR"
 *      "decidir: freio + velocidade boa + carregador on -> NENHUMA"
 *      "decidir: freio + parado + carregador off -> NENHUMA"
 *      "decidir: freio + parado + carregador on -> DESLIGAR"
 *      "decidir: freio solto + carregador on -> DESLIGAR"
 *      "decidir: freio solto + carregador off -> NENHUMA"
 *      "decidir: velocidade exatamente no minimo liga (limite)"
 *                         5 km/h liga; 4,99 km/h não liga.
 *      "decidir: velocidade NaN conta como parado"
 *    [hw] ciclo de vida
 *      "start com cfg NULL retorna INVALID_ARG"
 *      "start com fila NULL retorna INVALID_ARG"          cada uma das duas filas.
 *      "start duplo retorna INVALID_STATE"
 *      "stop sem start retorna INVALID_STATE"
 *      "start, stop e start de novo funcionam"
 *      "stats com ponteiro NULL retorna INVALID_ARG"
 *      "pilha livre vale 0 quando a task nao existe"
 *    [integ] laço de retorno no pino do freio
 *      "apertar o freio em movimento liga o carregador"
 *      "apertar o freio gera o evento FREIO_ACIONADO"
 *      "apertar o freio atualiza o bike_state e conta a frenagem"
 *      "soltar o freio desliga o carregador"
 *      "soltar o freio gera o evento FREIO_SOLTO"
 *      "freio com a bicicleta parada nao liga o carregador, mas registra"
 *      "velocidade cai abaixo do minimo com freio apertado: carregador desliga"
 *                         sem borda no pino: exercita a reavaliação periódica.
 *      "ressaltos que terminam com o freio apertado geram UM evento"
 *      "ruido que termina em repouso nao aciona o freio"
 *      "fila de eventos cheia: descarta, conta e a task continua viva"
 *                         fila de 1 posição, 2 eventos: 1 descarte.
 *      "latencia da borda ao evento fica abaixo do limite"  < 120 ms.
 *      "a pilha da task tem sobra depois de um ciclo completo"  >= 256 bytes.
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

#include "actuators.h"
#include "bike_state.h"
#include "sensors_irq.h"
#include "task_freio.h"
#include "tasks_config.h"
#include "tasks_eventos.h"
#include "test_fixture.h"

/* Etiquetas do menu do Unity: permitem executar cada grupo separadamente. */
#define TAG_LOGICA  "[task_freio][logica]"
#define TAG_HW      "[task_freio][hw]"
#define TAG_INTEG   "[task_freio][integ]"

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

/* Pino do freio e níveis ativo e ocioso, conforme a polaridade do
 * menuconfig (CONFIG_BIKE_FREIO_ATIVO_ALTO). */
#define PIN_FREIO   ((gpio_num_t)CONFIG_BIKE_GPIO_FREIO)
#ifdef CONFIG_BIKE_FREIO_ATIVO_ALTO
#define NIVEL_FREIO_ATIVO    1
#define NIVEL_FREIO_OCIOSO   0
#else
#define NIVEL_FREIO_ATIVO    0
#define NIVEL_FREIO_OCIOSO   1
#endif

/* ---------------------------------------------------------------------------
 * Constantes de teste.
 *   VELOCIDADE_BOA_KMH     : 20 km/h, acima de VELOCIDADE_MIN_REGEN_KMH (5 km/h).
 *   ESPERA_ASSENTAR_MS     : 100 ms, maior que a janela anti-ressalto da ISR.
 *   ESPERA_EVENTO_MS       : 300 ms, teto para ISR, assentamento e task.
 *   ESPERA_SEM_EVENTO_MS   : 300 ms, espera que demonstra ausência de evento.
 *   LATENCIA_MAX_MS        : 120 ms, limite da borda ao evento: assentamento
 *                            (FREIO_ASSENTAR_MS, 25 ms no padrão) mais folga.
 *   PULSOS_RESSALTO_IMPAR  : 5 bordas, terminando com o freio acionado.
 *   PULSOS_RESSALTO_PAR    : 6 bordas, terminando em repouso.
 *   STACK_MARGEM_MIN_BYTES : 256 bytes, sobra mínima de pilha exigida.
 *   FILA_EVENTOS_PEQUENA   : 1 posição, no teste de fila cheia.
 * ------------------------------------------------------------------------- */
#define VELOCIDADE_BOA_KMH       20.0f   /* bem acima de VELOCIDADE_MIN_REGEN_KMH */
#define ESPERA_ASSENTAR_MS       100     /* maior que a janela da ISR: descarta ruído do isolamento */
#define ESPERA_EVENTO_MS         300     /* teto: ISR + assentamento + task      */
#define ESPERA_SEM_EVENTO_MS     300     /* espera que demonstra a ausência de evento */
#define LATENCIA_MAX_MS          120     /* da borda ao evento: assentamento (25) + folga */
#define PULSOS_RESSALTO_IMPAR    5       /* termina acionado */
#define PULSOS_RESSALTO_PAR      6       /* termina em repouso */
#define STACK_MARGEM_MIN_BYTES   256U
#define FILA_EVENTOS_PEQUENA     1U

/**
 * @brief Monta a configuração padrão da Task Freio com as filas da fixture.
 *
 * @return Configuração com `g_q_isr_freio` e `g_q_eventos`; demais campos
 *         zerados (valores padrão da task).
 *
 * @par Contexto de execução
 * Task do Unity. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - filas `g_q_isr_freio` e `g_q_eventos` (test_fixture.c): apenas lidas.
 *
 * @par Chamada por
 * `iniciar_task` e testes `[hw]` deste arquivo.
 */
static task_freio_cfg_t cfg_padrao(void) {
    const task_freio_cfg_t c = { .fila_freio_isr = g_q_isr_freio, .fila_eventos = g_q_eventos };
    return c;
}

/**
 * @brief Inicia a Task Freio com a configuração padrão e exige ESP_OK.
 *
 * @par Contexto de execução
 * Task do Unity. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - filas `g_q_isr_freio` (consumida pela task) e `g_q_eventos` (produzida
 *   pela task).
 *
 * @par Chamada por
 * Testes `[hw]` e `[integ]` deste arquivo.
 */
static void iniciar_task(void) {
    const task_freio_cfg_t c = cfg_padrao();
    ASSERT_ESP_OK(task_freio_start(&c));
}

/**
 * @brief Aciona (`apertar_freio`) ou solta (`soltar_freio`) o freio pelo
 *        laço de retorno, escrevendo o nível ativo ou ocioso no pino.
 *
 * @par Contexto de execução
 * Task do Unity. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - pino `PIN_FREIO` (GPIO): a borda dispara a ISR do freio, que produz em
 *   `g_q_isr_freio`.
 *
 * @par Chamada por
 * Testes `[integ]` deste arquivo.
 */
static void apertar_freio(void) { ESP_ERROR_CHECK(gpio_set_level(PIN_FREIO, NIVEL_FREIO_ATIVO)); }
static void soltar_freio(void)  { ESP_ERROR_CHECK(gpio_set_level(PIN_FREIO, NIVEL_FREIO_OCIOSO)); }

/**
 * @brief Aguarda um evento da Task Freio na fila de eventos.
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

/**
 * @brief Lê do driver o estado real do relé do carregador.
 *
 * @return true se o relé estiver ligado; falha de leitura reinicia a placa
 *         (`ESP_ERROR_CHECK`).
 *
 * @par Contexto de execução
 * Task do Unity. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - relé do carregador (actuators): apenas lido; o dono é a Task Freio.
 *
 * @par Chamada por
 * Testes `[integ]` deste arquivo.
 */
static bool carregador_ligado(void) {
    bool l = false;
    ESP_ERROR_CHECK(actuators_carregador_esta_ligado(&l));
    return l;
}

/* ============================================================================
 *  [logica] task_freio_decidir
 * ========================================================================== */

TEST_CASE("decidir: freio + velocidade boa + carregador off -> LIGAR", TAG_LOGICA) {
    TEST_ASSERT_EQUAL(FREIO_ACAO_LIGAR_CARREGADOR, task_freio_decidir(true, false, 20.0f));
}

TEST_CASE("decidir: freio + velocidade boa + carregador on -> NENHUMA", TAG_LOGICA) {
    TEST_ASSERT_EQUAL(FREIO_ACAO_NENHUMA, task_freio_decidir(true, true, 20.0f));
}

TEST_CASE("decidir: freio + parado + carregador off -> NENHUMA", TAG_LOGICA) {
    TEST_ASSERT_EQUAL(FREIO_ACAO_NENHUMA, task_freio_decidir(true, false, 0.0f));
}

TEST_CASE("decidir: freio + parado + carregador on -> DESLIGAR", TAG_LOGICA) {
    TEST_ASSERT_EQUAL(FREIO_ACAO_DESLIGAR_CARREGADOR, task_freio_decidir(true, true, 0.0f));
}

TEST_CASE("decidir: freio solto + carregador on -> DESLIGAR", TAG_LOGICA) {
    TEST_ASSERT_EQUAL(FREIO_ACAO_DESLIGAR_CARREGADOR, task_freio_decidir(false, true, 20.0f));
}

TEST_CASE("decidir: freio solto + carregador off -> NENHUMA", TAG_LOGICA) {
    TEST_ASSERT_EQUAL(FREIO_ACAO_NENHUMA, task_freio_decidir(false, false, 20.0f));
}

TEST_CASE("decidir: velocidade exatamente no minimo liga (limite)", TAG_LOGICA) {
    TEST_ASSERT_EQUAL(FREIO_ACAO_LIGAR_CARREGADOR,
                      task_freio_decidir(true, false, VELOCIDADE_MIN_REGEN_KMH));
    TEST_ASSERT_EQUAL(FREIO_ACAO_NENHUMA,
                      task_freio_decidir(true, false, VELOCIDADE_MIN_REGEN_KMH - 0.01f));
}

TEST_CASE("decidir: velocidade NaN conta como parado", TAG_LOGICA) {
    TEST_ASSERT_EQUAL(FREIO_ACAO_NENHUMA, task_freio_decidir(true, false, NAN));
    TEST_ASSERT_EQUAL(FREIO_ACAO_DESLIGAR_CARREGADOR, task_freio_decidir(true, true, NAN));
}

/* ============================================================================
 *  [hw] ciclo de vida
 * ========================================================================== */

TEST_CASE("start com cfg NULL retorna INVALID_ARG", TAG_HW) {
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_freio_start(NULL));
}

TEST_CASE("start com fila NULL retorna INVALID_ARG", TAG_HW) {
    task_freio_cfg_t c = cfg_padrao();
    c.fila_eventos = NULL;
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_freio_start(&c));
    c = cfg_padrao();
    c.fila_freio_isr = NULL;
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_freio_start(&c));
}

TEST_CASE("start duplo retorna INVALID_STATE", TAG_HW) {
    iniciar_task();
    fixture_silenciar_modulos(ESP_LOG_NONE);
    const task_freio_cfg_t c = cfg_padrao();
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_freio_start(&c));
}

TEST_CASE("stop sem start retorna INVALID_STATE", TAG_HW) {
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_freio_stop());
}

TEST_CASE("start, stop e start de novo funcionam", TAG_HW) {
    iniciar_task();
    ASSERT_ESP_OK(task_freio_stop());
    iniciar_task();
}

TEST_CASE("stats com ponteiro NULL retorna INVALID_ARG", TAG_HW) {
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_freio_stats_obter(NULL));
}

TEST_CASE("pilha livre vale 0 quando a task nao existe", TAG_HW) {
    TEST_ASSERT_EQUAL_UINT32(0, task_freio_stack_livre_bytes());
}

/* ============================================================================
 *  [integ] comportamento da task (loopback)
 * ========================================================================== */

TEST_CASE("apertar o freio em movimento liga o carregador", TAG_INTEG) {
    iniciar_task();
    apertar_freio();

    evento_t e;
    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&e, ESPERA_EVENTO_MS), "task nao reagiu");
    TEST_ASSERT_TRUE(carregador_ligado());
}

TEST_CASE("apertar o freio gera o evento FREIO_ACIONADO", TAG_INTEG) {
    iniciar_task();
    apertar_freio();

    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_EQUAL(EVT_FREIO_ACIONADO, e.tipo);
}

TEST_CASE("apertar o freio atualiza o bike_state e conta a frenagem", TAG_INTEG) {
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

TEST_CASE("soltar o freio desliga o carregador", TAG_INTEG) {
    iniciar_task();
    apertar_freio();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_TRUE(carregador_ligado());          /* precondição: sem ela o teste nada demonstra */

    soltar_freio();
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_FALSE(carregador_ligado());
}

TEST_CASE("soltar o freio gera o evento FREIO_SOLTO", TAG_INTEG) {
    iniciar_task();
    apertar_freio();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));

    soltar_freio();
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_EQUAL(EVT_FREIO_SOLTO, e.tipo);
}

TEST_CASE("freio com a bicicleta parada nao liga o carregador, mas registra", TAG_INTEG) {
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

TEST_CASE("velocidade cai abaixo do minimo com freio apertado: carregador desliga", TAG_INTEG) {
    iniciar_task();
    apertar_freio();
    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    TEST_ASSERT_TRUE(carregador_ligado());

    /* A bicicleta quase parou, sem nenhuma borda no pino: apenas a
     * reavaliação periódica (FREIO_REAVALIAR_MS) detecta a mudança. */
    ASSERT_ESP_OK(bike_state_set_velocidade(0.0f, 0));
    vTaskDelay(pdMS_TO_TICKS(2U * FREIO_REAVALIAR_MS + 50U));
    TEST_ASSERT_FALSE(carregador_ligado());
}

TEST_CASE("ressaltos que terminam com o freio apertado geram UM evento", TAG_INTEG) {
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

TEST_CASE("ruido que termina em repouso nao aciona o freio", TAG_INTEG) {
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

TEST_CASE("fila de eventos cheia: descarta, conta e a task continua viva", TAG_INTEG) {
    /* ARRANGE: fila de eventos de 1 posição, que nenhuma task esvazia. */
    vQueueDelete(g_q_eventos);
    g_q_eventos = xQueueCreate(FILA_EVENTOS_PEQUENA, EVENTO_ITEM_SIZE);
    TEST_ASSERT_NOT_NULL(g_q_eventos);
    fixture_silenciar_modulos(ESP_LOG_ERROR);       /* o aviso de descarte é esperado aqui */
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

TEST_CASE("latencia da borda ao evento fica abaixo do limite", TAG_INTEG) {
    iniciar_task();
    const int64_t t0 = esp_timer_get_time();
    apertar_freio();

    evento_t e;
    TEST_ASSERT_TRUE(receber_evento(&e, ESPERA_EVENTO_MS));
    const int32_t latencia_ms = (int32_t)((e.t_us - t0) / 1000);
    TEST_ASSERT_TRUE_MESSAGE(latencia_ms < LATENCIA_MAX_MS, "reacao lenta demais");
}

TEST_CASE("a pilha da task tem sobra depois de um ciclo completo", TAG_INTEG) {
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
 *  COMPORTAMENTO ESPERADO EM EXECUÇÃO
 * ============================================================================
 *  1. Com os módulos dos GPIO 25, 26, 27 e 33 e a carga do relé
 *     desconectados, executar por tag: [logica] (8), [hw] (7), [integ] (12):
 *     27 testes.
 *  2. No log do [integ], a sequência esperada é:
 *        I (...) task_freio: iniciada (prio 4, pilha 3072 bytes, reavalia a cada 100 ms)
 *        I (...) actuators: carregador LIGADO
 *        I (...) task_freio: freio ACIONADO (20.0 km/h, carregador ligado)
 *        I (...) actuators: carregador desligado
 *        I (...) task_freio: freio solto
 *     O relé é acionado antes do envio do evento.
 *  3. O teste de fila cheia provoca o aviso "fila de eventos cheia" (nível W),
 *     suprimido pela fixture; trata-se do comportamento sob teste.
 *  4. Latência acima do limite indica *tick* lento ou task de prioridade
 *     maior ocupando a CPU; os fatores determinantes são FREIO_ASSENTAR_MS e
 *     as prioridades em tasks_config.h.
 *
 * ============================================================================
 *  RESTRIÇÕES E CUIDADOS DE USO
 * ============================================================================
 *  1. Ler o pino do freio em laço sem bloqueio (*busy-wait*) impede a
 *     execução da task IDLE e dispara o *watchdog*.
 *  2. O nível lido na ISR pode ser ruído; a decisão deve usar a releitura do
 *     pino após o assentamento.
 *  3. `xQueueSend` com `portMAX_DELAY` para a fila da Assistência faria a
 *     Task Freio aguardar uma task de prioridade menor.
 *  4. Excluir a task externamente (`vTaskDelete(handle)`) enquanto ela
 *     detém a exclusão mútua (*mutex*) do bike_state deixa o mutex preso.
 *  5. O TCB e a pilha estáticos não devem ser reutilizados antes que a task
 *     IDLE conclua a limpeza da task excluída.
 *  6. `pdMS_TO_TICKS` arredonda para baixo (por exemplo, 25 ms tornam-se
 *     20 ms com *tick* de 10 ms), o que encurtaria a espera abaixo da janela
 *     do contato; por isso a task usa arredondamento para cima.
 *  7. A Task Freio não comanda o motor: o motor tem dono único (Task
 *     Assistência).
 *  8. Esvaziar a fila da ISR depois de reler o pino perderia um evento que
 *     chegasse entre as duas operações; o esvaziamento precede a releitura.
 *  9. O dimensionamento da pilha deve basear-se na marca d'água
 *     (*high-water mark*) medida, pois `ESP_LOGI` consome cerca de 1 KB.
 * ============================================================================
 */
