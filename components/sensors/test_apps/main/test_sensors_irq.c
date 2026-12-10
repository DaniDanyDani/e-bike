/*
 * ============================================================================
 *  test_sensors_irq.c  -  Testes dos sensores lidos por interrupção
 *                         (sensors_irq.c: freio, botão de assistência, Hall)
 * ============================================================================
 *
 *  OBJETIVO DO GRUPO
 *    Verificar a lógica pura da janela anti-ressalto, o ciclo de vida do
 *    módulo de interrupção (init/deinit, argumentos e estado inválidos), a
 *    geração real de eventos e de pulsos pelas ISRs, o descarte contado com
 *    a fila cheia e, com os módulos conectados, a polaridade e a fiação.
 *
 *  TAGS
 *    `[sensors][logica]` (macro `TAG_LOGICA`): `sensors_janela_aceita`
 *        (função pura).
 *    `[sensors][irq]` (macro `TAG_IRQ`): laço de retorno (*loopback*): o
 *        próprio teste aciona o pino configurado como entrada e saída
 *        (`GPIO_MODE_INPUT_OUTPUT`), e a ISR é disparada de fato, sem
 *        sensor.
 *    `[sensors][lab]` (macro `TAG_LAB`): exigem os módulos conectados e
 *        interação humana.
 *
 *  PRECONDIÇÕES DE HARDWARE
 *    - `[logica]`: apenas a placa ESP32.
 *    - `[irq]`: desconectar os módulos dos GPIO 25 (botão), 26 (Hall) e 27
 *      (freio), valores padrão do menuconfig: o teste aplica tensão nesses
 *      pinos e entraria em conflito com a saída do módulo.
 *    - `[lab]`: módulos do freio, do botão e do Hall conectados; não usar
 *      laço de retorno.
 *
 *  FIXTURE
 *    `setUp` e `tearDown` estão em test_sensors.c (inicializam e liberam o
 *    sensors.c). A desmontagem chama `irq_teste_encerrar`, que remove as
 *    ISRs e a fila criadas aqui. Cada teste de interrupção monta o próprio
 *    estado com `irq_preparar` (cria a fila e chama `sensors_irq_init`) e,
 *    nos testes de laço de retorno, `irq_isolar_pinos` (coloca os pinos em
 *    repouso e descarta eventos e pulsos espúrios).
 *    Nos testes, a mesma fila (`s_fila`) recebe os eventos do freio e do
 *    botão.
 *
 *  O QUE CADA TEST_CASE VERIFICA (27 casos: 6 `[logica]`, 17 `[irq]`, 4 `[lab]`)
 *    [logica] janela anti-ressalto
 *      "janela: primeira borda (ultimo < 0) e sempre aceita"
 *      "janela: borda dentro da janela e rejeitada"          10 ms < 20 ms.
 *      "janela: borda exatamente na janela e aceita (limite)"
 *      "janela: borda 1 us antes do limite e rejeitada"
 *      "janela: janela zero aceita qualquer borda"
 *      "janela: relogio que voltou (agora < ultimo) e rejeitado"
 *    [irq] ciclo de vida
 *      "irq_init com fila do freio NULL retorna INVALID_ARG"
 *      "irq_init com fila do botao NULL retorna INVALID_ARG"
 *      "irq_init duplo retorna INVALID_STATE"
 *      "irq_deinit sem init retorna INVALID_STATE"
 *      "irq_deinit seguido de init permite reinicializar"
 *      "leituras antes do irq_init retornam INVALID_STATE"
 *      "ponteiros NULL nas leituras retornam INVALID_ARG"
 *    [irq] freio e botão (a ISR dispara de fato)
 *      "freio: apertar gera um evento FREIO com ativo=true"  tipo, nível e instante.
 *      "freio: soltar gera um segundo evento com ativo=false"
 *      "freio: ressaltos dentro da janela geram UM evento so"
 *      "freio_acionado reflete o nivel real do pino"
 *      "botao: apertar gera evento BOTAO (e nao FREIO)"
 *      "botao_pressionado reflete o nivel real do pino"
 *    [irq] Hall
 *      "hall: N pulsos espacados sao contados como N"        5 pulsos.
 *      "hall: pulsos dentro da janela contam como um so (glitch)"
 *      "hall: coletar zera o contador"
 *    [irq] fila cheia
 *      "fila cheia: eventos excedentes sao descartados e contados"
 *                                     fila de 2 posições, 6 eventos: 4 descartes.
 *    [lab] módulos conectados
 *      "LAB: freio em repouso deve ser false"                detecta polaridade invertida.
 *      "LAB: apertar o freio gera evento"
 *      "LAB: apertar o botao de assistencia gera evento"
 *      "LAB: passar o ima pelo Hall incrementa o contador"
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
#include "esp_log.h"
#include "esp_timer.h"
#include "unity.h"

#include "sensors.h"
#include "sensors_irq.h"
#include "sensors_private.h"
#include "test_common.h"

/* Tags do menu do Unity: permitem executar cada grupo separadamente. */
#define TAG_LOGICA  "[sensors][logica]"
#define TAG_IRQ     "[sensors][irq]"
#define TAG_LAB     "[sensors][lab]"

/* ---------------------------------------------------------------------------
 * Constantes de teste.
 *   FILA_PROF          : profundidade da fila nos testes comuns (8 eventos).
 *   FILA_PROF_PEQUENA  : profundidade no teste de fila cheia (2 eventos).
 *   ESPERA_EVENTO_MS   : tempo máximo para a ISR e a fila entregarem um
 *                        evento (100 ms).
 *   ESPERA_ASSENTAR_MS : espera após colocar os pinos em repouso (100 ms),
 *                        maior que as janelas padrão (20 ms no freio e no
 *                        botão, 10 ms no Hall), para descartar bordas
 *                        espúrias geradas pelo isolamento.
 *   MARGEM_TICKS       : folga além da janela, em *ticks* (2).
 *   PULSOS_HALL        : pulsos gerados no teste de contagem (5).
 *   REPETICOES_RUIDO   : bordas geradas no teste de ressalto (6).
 *   EVENTOS_ENVIADOS   : eventos gerados no teste de fila cheia (6).
 *   LAB_JANELA_MS      : tempo concedido à interação humana (8000 ms).
 * ------------------------------------------------------------------------- */
#define FILA_PROF           8
#define FILA_PROF_PEQUENA   2
#define ESPERA_EVENTO_MS    100      /* teto para a ISR+fila entregarem   */
#define ESPERA_ASSENTAR_MS  100      /* > maior janela (20 ms): descarta ruído do isolamento */
#define MARGEM_TICKS        2        /* folga além da janela, em ticks     */
#define PULSOS_HALL         5
#define REPETICOES_RUIDO    6
#define EVENTOS_ENVIADOS    6        /* para o teste de fila cheia         */
#define LAB_JANELA_MS       8000

/* Níveis elétricos de repouso e de acionamento, conforme a polaridade configurada. */
#define NIVEL_FREIO_ATIVO    (SENS_FREIO_ATIVO_ALTO ? 1 : 0)
#define NIVEL_FREIO_OCIOSO   (SENS_FREIO_ATIVO_ALTO ? 0 : 1)
#define NIVEL_BOTAO_ATIVO    (SENS_BOTAO_ATIVO_ALTO ? 1 : 0)
#define NIVEL_BOTAO_OCIOSO   (SENS_BOTAO_ATIVO_ALTO ? 0 : 1)
/* Hall: o pulso real é "ocioso -> outro -> ocioso"; conta-se UMA borda por
 * ciclo, qualquer que seja o tipo de borda configurado. */
#define NIVEL_HALL_OCIOSO    (SENS_HALL_BORDA_DESCIDA ? 1 : 0)
#define NIVEL_HALL_OUTRO     (SENS_HALL_BORDA_DESCIDA ? 0 : 1)

/* ---------------------------------------------------------------------------
 * Fila de eventos dos testes (recebe freio e botão). Criada por
 * `irq_preparar` ou pelos testes de argumento inválido; removida por
 * `irq_teste_encerrar`. Acessada somente pela task do Unity.
 * ------------------------------------------------------------------------- */
static QueueHandle_t s_fila = NULL;

/**
 * @brief Desfaz o estado dos testes de interrupção: remove as ISRs e a fila de teste.
 *
 * Ordem: (1) `sensors_irq_deinit` com o log silenciado (pode não haver init);
 * (2) restaura o log; (3) remove a fila, se existir. As ISRs são removidas
 * antes da fila, para que nenhuma ISR envie a uma fila já removida.
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueia.
 *
 * @par Recursos compartilhados
 * `s_fila` (escrita); estado de sensors_irq.c (via `sensors_irq_deinit`).
 *
 * @par Chamada por
 * test_sensors.c: `tearDown` (após cada TEST_CASE do app).
 */
void irq_teste_encerrar(void) {
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    (void)sensors_irq_deinit();
    esp_log_level_set("sensors_irq", ESP_LOG_INFO);
    if (s_fila != NULL) {
        vQueueDelete(s_fila);
        s_fila = NULL;
    }
}

/**
 * @brief Cria a fila de teste e inicializa o módulo de interrupção com ela (freio e botão na mesma fila).
 *
 * @param prof Profundidade da fila, em eventos.
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueia. Falha o teste se a fila não for criada ou se
 * `sensors_irq_init` falhar.
 *
 * @par Recursos compartilhados
 * `s_fila` (escrita); estado de sensors_irq.c.
 *
 * @par Chamada por
 * test_sensors_irq.c: TEST_CASE dos grupos `[irq]` e `[lab]`.
 */
static void irq_preparar(UBaseType_t prof) {
    s_fila = xQueueCreate(prof, SENSORS_EVT_ITEM_SIZE);
    TEST_ASSERT_NOT_NULL(s_fila);
    ASSERT_ESP_OK(sensors_irq_init(s_fila, s_fila));
}

/**
 * @brief Aguarda a duração de uma janela anti-ressalto mais `MARGEM_TICKS`, bloqueando a task (sem espera ativa).
 *
 * @param janela_ms Janela a aguardar, em ms.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante por `janela_ms` mais 2 *ticks*.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * test_sensors_irq.c: `pulso_hall` e TEST_CASE do freio e da fila cheia.
 */
static void esperar_fora_da_janela(int janela_ms) {
    vTaskDelay(pdMS_TO_TICKS(janela_ms) + MARGEM_TICKS);
}

/**
 * @brief Coloca os pinos do freio, do botão e do Hall em repouso por laço de retorno e descarta eventos e pulsos espúrios.
 *
 * Configurar o pino como saída pode gerar uma borda espúria; por isso
 * aguarda-se `ESPERA_ASSENTAR_MS` e, em seguida, esvaziam-se a fila e o
 * contador do Hall antes do teste propriamente dito.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante por `ESPERA_ASSENTAR_MS` (100 ms).
 *
 * @par Recursos compartilhados
 * GPIO do freio, do botão e do Hall (direção e nível); `s_fila` (esvaziada);
 * contador do Hall em sensors_irq.c (zerado por `sensors_hall_pulsos_coletar`).
 *
 * @par Chamada por
 * test_sensors_irq.c: TEST_CASE do grupo `[irq]` que usam laço de retorno.
 */
static void irq_isolar_pinos(void) {
    const gpio_num_t pinos[] = { SENS_PIN_FREIO, SENS_PIN_BOTAO, SENS_PIN_HALL };
    const int ociosos[]      = { NIVEL_FREIO_OCIOSO, NIVEL_BOTAO_OCIOSO, NIVEL_HALL_OCIOSO };
    for (unsigned i = 0; i < 3; i++) {
        ESP_ERROR_CHECK(gpio_set_direction(pinos[i], GPIO_MODE_INPUT_OUTPUT));
        ESP_ERROR_CHECK(gpio_set_level(pinos[i], ociosos[i]));
    }
    vTaskDelay(pdMS_TO_TICKS(ESPERA_ASSENTAR_MS));
    xQueueReset(s_fila);
    uint32_t lixo = 0;
    ESP_ERROR_CHECK(sensors_hall_pulsos_coletar(&lixo));
}

/**
 * @brief Aguarda um evento na fila de teste por até `espera_ms`.
 *
 * @param evt Destino do evento (pertence ao chamador).
 * @param espera_ms Tempo máximo de espera, em ms.
 * @return true se um evento foi recebido.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante por até `espera_ms`.
 *
 * @par Recursos compartilhados
 * `s_fila` (consumidor; produtora: ISR do freio ou do botão).
 *
 * @par Chamada por
 * test_sensors_irq.c: TEST_CASE do freio, do botão e do grupo `[lab]`.
 */
static bool receber_evento(sensors_evt_t *evt, int espera_ms) {
    return xQueueReceive(s_fila, evt, pdMS_TO_TICKS(espera_ms)) == pdTRUE;
}

/* ============================================================================
 *  [logica] sensors_janela_aceita
 * ========================================================================== */

TEST_CASE("janela: primeira borda (ultimo < 0) e sempre aceita", TAG_LOGICA) {
    TEST_ASSERT_TRUE(sensors_janela_aceita(-1, 0, 20000));
}

TEST_CASE("janela: borda dentro da janela e rejeitada", TAG_LOGICA) {
    TEST_ASSERT_FALSE(sensors_janela_aceita(1000000, 1010000, 20000));   /* 10 ms < 20 ms */
}

TEST_CASE("janela: borda exatamente na janela e aceita (limite)", TAG_LOGICA) {
    TEST_ASSERT_TRUE(sensors_janela_aceita(1000000, 1020000, 20000));    /* 20 ms == 20 ms */
}

TEST_CASE("janela: borda 1 us antes do limite e rejeitada", TAG_LOGICA) {
    TEST_ASSERT_FALSE(sensors_janela_aceita(1000000, 1019999, 20000));
}

TEST_CASE("janela: janela zero aceita qualquer borda", TAG_LOGICA) {
    TEST_ASSERT_TRUE(sensors_janela_aceita(1000000, 1000000, 0));
}

TEST_CASE("janela: relogio que voltou (agora < ultimo) e rejeitado", TAG_LOGICA) {
    TEST_ASSERT_FALSE(sensors_janela_aceita(2000000, 1000000, 20000));
}

/* ============================================================================
 *  [irq] ciclo de vida
 * ========================================================================== */

TEST_CASE("irq_init com fila do freio NULL retorna INVALID_ARG", TAG_IRQ) {
    s_fila = xQueueCreate(FILA_PROF, SENSORS_EVT_ITEM_SIZE);
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_irq_init(NULL, s_fila));
}

TEST_CASE("irq_init com fila do botao NULL retorna INVALID_ARG", TAG_IRQ) {
    s_fila = xQueueCreate(FILA_PROF, SENSORS_EVT_ITEM_SIZE);
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_irq_init(s_fila, NULL));
}

TEST_CASE("irq_init duplo retorna INVALID_STATE", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_irq_init(s_fila, s_fila));
}

TEST_CASE("irq_deinit sem init retorna INVALID_STATE", TAG_IRQ) {
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_irq_deinit());
}

TEST_CASE("irq_deinit seguido de init permite reinicializar", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    ASSERT_ESP_OK(sensors_irq_deinit());
    ASSERT_ESP_OK(sensors_irq_init(s_fila, s_fila));
}

TEST_CASE("leituras antes do irq_init retornam INVALID_STATE", TAG_IRQ) {
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    bool b = false;
    uint32_t n = 0;
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_freio_acionado(&b));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_botao_pressionado(&b));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_hall_pulsos_coletar(&n));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_eventos_perdidos_obter(&n));
}

TEST_CASE("ponteiros NULL nas leituras retornam INVALID_ARG", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_freio_acionado(NULL));
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_botao_pressionado(NULL));
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_hall_pulsos_coletar(NULL));
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_eventos_perdidos_obter(NULL));
}

/* ============================================================================
 *  [irq] freio e botão (LOOPBACK: a ISR dispara de verdade)
 * ========================================================================== */

TEST_CASE("freio: apertar gera um evento FREIO com ativo=true", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();

    const int64_t antes = esp_timer_get_time();
    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_FREIO, NIVEL_FREIO_ATIVO));   /* "aperta" */

    sensors_evt_t evt;
    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&evt, ESPERA_EVENTO_MS), "ISR nao entregou o evento");
    TEST_ASSERT_EQUAL(SENSORS_EVT_FREIO, evt.tipo);
    TEST_ASSERT_TRUE(evt.ativo_na_isr);
    TEST_ASSERT_TRUE(evt.t_us >= antes && evt.t_us <= esp_timer_get_time());
}

TEST_CASE("freio: soltar gera um segundo evento com ativo=false", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();
    sensors_evt_t evt;

    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_FREIO, NIVEL_FREIO_ATIVO));
    TEST_ASSERT_TRUE(receber_evento(&evt, ESPERA_EVENTO_MS));
    esperar_fora_da_janela(CONFIG_BIKE_FREIO_DEBOUNCE_MS);
    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_FREIO, NIVEL_FREIO_OCIOSO));  /* "solta" */

    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&evt, ESPERA_EVENTO_MS), "evento de soltar nao chegou");
    TEST_ASSERT_FALSE(evt.ativo_na_isr);
}

TEST_CASE("freio: ressaltos dentro da janela geram UM evento so", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();

    /* Simula um contato com ressalto: várias bordas em microssegundos. */
    for (int i = 0; i < REPETICOES_RUIDO; i++) {
        ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_FREIO,
            (i % 2 == 0) ? NIVEL_FREIO_ATIVO : NIVEL_FREIO_OCIOSO));
    }
    vTaskDelay(pdMS_TO_TICKS(ESPERA_EVENTO_MS));
    TEST_ASSERT_EQUAL_UINT(1, uxQueueMessagesWaiting(s_fila));
}

TEST_CASE("freio_acionado reflete o nivel real do pino", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();
    bool acionado = true;

    ASSERT_ESP_OK(sensors_freio_acionado(&acionado));
    TEST_ASSERT_FALSE(acionado);                                         /* ocioso */
    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_FREIO, NIVEL_FREIO_ATIVO));
    ASSERT_ESP_OK(sensors_freio_acionado(&acionado));
    TEST_ASSERT_TRUE(acionado);
}

TEST_CASE("botao: apertar gera evento BOTAO (e nao FREIO)", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();
    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_BOTAO, NIVEL_BOTAO_ATIVO));

    sensors_evt_t evt;
    TEST_ASSERT_TRUE(receber_evento(&evt, ESPERA_EVENTO_MS));
    TEST_ASSERT_EQUAL(SENSORS_EVT_BOTAO, evt.tipo);
    TEST_ASSERT_EQUAL_UINT(0, uxQueueMessagesWaiting(s_fila));           /* nenhum evento extra */
}

TEST_CASE("botao_pressionado reflete o nivel real do pino", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();
    bool pressionado = true;

    ASSERT_ESP_OK(sensors_botao_pressionado(&pressionado));
    TEST_ASSERT_FALSE(pressionado);
    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_BOTAO, NIVEL_BOTAO_ATIVO));
    ASSERT_ESP_OK(sensors_botao_pressionado(&pressionado));
    TEST_ASSERT_TRUE(pressionado);
}

/* ============================================================================
 *  [irq] Hall
 * ========================================================================== */

/**
 * @brief Gera, por laço de retorno, um pulso completo do ímã (ocioso -> outro -> ocioso) e aguarda a janela do Hall.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante por `MARGEM_TICKS` (nível ativo) e, depois,
 * pela janela do Hall (`CONFIG_BIKE_HALL_DEBOUNCE_MS`) mais `MARGEM_TICKS`.
 *
 * @par Recursos compartilhados
 * GPIO do Hall (nível); dispara `isr_hall`, que incrementa o contador de
 * sensors_irq.c.
 *
 * @par Chamada por
 * test_sensors_irq.c: TEST_CASE "hall: N pulsos..." e "hall: coletar zera...".
 */
static void pulso_hall(void) {
    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_HALL, NIVEL_HALL_OUTRO));
    vTaskDelay(MARGEM_TICKS);
    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_HALL, NIVEL_HALL_OCIOSO));
    esperar_fora_da_janela(CONFIG_BIKE_HALL_DEBOUNCE_MS);
}

TEST_CASE("hall: N pulsos espacados sao contados como N", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();
    for (int i = 0; i < PULSOS_HALL; i++) {
        pulso_hall();
    }
    uint32_t pulsos = 0;
    ASSERT_ESP_OK(sensors_hall_pulsos_coletar(&pulsos));
    TEST_ASSERT_EQUAL_UINT32(PULSOS_HALL, pulsos);
}

TEST_CASE("hall: pulsos dentro da janela contam como um so (glitch)", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();
    /* Dois ciclos completos em microssegundos: bem dentro da janela. */
    for (int i = 0; i < 2; i++) {
        ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_HALL, NIVEL_HALL_OUTRO));
        ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_HALL, NIVEL_HALL_OCIOSO));
    }
    vTaskDelay(pdMS_TO_TICKS(ESPERA_EVENTO_MS));
    uint32_t pulsos = 0;
    ASSERT_ESP_OK(sensors_hall_pulsos_coletar(&pulsos));
    TEST_ASSERT_EQUAL_UINT32(1, pulsos);
}

TEST_CASE("hall: coletar zera o contador", TAG_IRQ) {
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();
    pulso_hall();
    uint32_t pulsos = 0;
    ASSERT_ESP_OK(sensors_hall_pulsos_coletar(&pulsos));
    TEST_ASSERT_EQUAL_UINT32(1, pulsos);
    ASSERT_ESP_OK(sensors_hall_pulsos_coletar(&pulsos));
    TEST_ASSERT_EQUAL_UINT32(0, pulsos);
}

/* ============================================================================
 *  [irq] fila cheia
 * ========================================================================== */

TEST_CASE("fila cheia: eventos excedentes sao descartados e contados", TAG_IRQ) {
    irq_preparar(FILA_PROF_PEQUENA);       /* comporta 2 eventos */
    irq_isolar_pinos();
    uint32_t perdidos_antes = 0;
    ASSERT_ESP_OK(sensors_eventos_perdidos_obter(&perdidos_antes));

    /* 6 bordas, cada uma fora da janela do freio: 6 eventos tentados. */
    for (int i = 0; i < EVENTOS_ENVIADOS; i++) {
        ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_FREIO,
            (i % 2 == 0) ? NIVEL_FREIO_ATIVO : NIVEL_FREIO_OCIOSO));
        esperar_fora_da_janela(CONFIG_BIKE_FREIO_DEBOUNCE_MS);
    }
    uint32_t perdidos_depois = 0;
    ASSERT_ESP_OK(sensors_eventos_perdidos_obter(&perdidos_depois));

    TEST_ASSERT_EQUAL_UINT(FILA_PROF_PEQUENA, uxQueueMessagesWaiting(s_fila));
    TEST_ASSERT_EQUAL_UINT32(EVENTOS_ENVIADOS - FILA_PROF_PEQUENA, perdidos_depois - perdidos_antes);
}

/* ============================================================================
 *  [lab] com os módulos conectados (sem laço de retorno)
 * ========================================================================== */

TEST_CASE("LAB: freio em repouso deve ser false", TAG_LAB) {
    irq_preparar(FILA_PROF);
    bool acionado = true;
    ASSERT_ESP_OK(sensors_freio_acionado(&acionado));
    TEST_ASSERT_FALSE_MESSAGE(acionado, "veio true em repouso: inverta BIKE_FREIO_ATIVO_ALTO ou confira a fiacao");
}

TEST_CASE("LAB: apertar o freio gera evento", TAG_LAB) {
    irq_preparar(FILA_PROF);
    ESP_LOGW("lab", ">>> APERTE o freio dentro de %d s <<<", LAB_JANELA_MS / 1000);
    sensors_evt_t evt;
    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&evt, LAB_JANELA_MS), "nenhum evento: confira fiacao/GPIO/pull-up");
    TEST_ASSERT_EQUAL(SENSORS_EVT_FREIO, evt.tipo);
}

TEST_CASE("LAB: apertar o botao de assistencia gera evento", TAG_LAB) {
    irq_preparar(FILA_PROF);
    ESP_LOGW("lab", ">>> APERTE o botao dentro de %d s <<<", LAB_JANELA_MS / 1000);
    sensors_evt_t evt;
    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&evt, LAB_JANELA_MS), "nenhum evento: confira fiacao/GPIO/pull-up");
    TEST_ASSERT_EQUAL(SENSORS_EVT_BOTAO, evt.tipo);
}

TEST_CASE("LAB: passar o ima pelo Hall incrementa o contador", TAG_LAB) {
    irq_preparar(FILA_PROF);
    uint32_t zero = 0;
    ASSERT_ESP_OK(sensors_hall_pulsos_coletar(&zero));      /* zera */
    ESP_LOGW("lab", ">>> PASSE o ima pelo KY-003 algumas vezes em %d s <<<", LAB_JANELA_MS / 1000);
    vTaskDelay(pdMS_TO_TICKS(LAB_JANELA_MS));
    uint32_t pulsos = 0;
    ASSERT_ESP_OK(sensors_hall_pulsos_coletar(&pulsos));
    TEST_ASSERT_TRUE_MESSAGE(pulsos >= 1, "nenhum pulso: confira fiacao, GPIO e BORDA_DESCIDA");
}

/*
 * ============================================================================
 *  COMPORTAMENTO ESPERADO EM EXECUÇÃO
 * ============================================================================
 *  1. Com os módulos desconectados dos GPIO 25, 26 e 27, executar [irq]
 *     (17 testes). Esperado: apenas linhas I (init) e PASS; nenhuma linha
 *     "E (" de sensors_irq.
 *  2. Executar [logica]: 44 testes no app (38 em test_sensors.c e 6 de
 *     janela neste arquivo).
 *  3. Reconectar os módulos e executar [lab] seguindo as mensagens ">>>".
 *     Falha em "freio em repouso": inverter BIKE_FREIO_ATIVO_ALTO.
 *     Nenhum evento ao acionar: conferir o pull-up (BIKE_FREIO_PULLUP_INTERNO).
 *  4. Total do componente: 44 [logica] + 8 [hw] + 17 [irq] + 10 [lab] = 79.
 *
 * ============================================================================
 *  RESTRIÇÕES E CUIDADOS DE USO
 * ============================================================================
 *  1. `xQueueSend` (sem `FromISR`) ou exclusão mútua (*mutex*) dentro da ISR
 *     provocam falha ou asserção.
 *  2. Fila criada com tamanho de item diferente do evento corrompe memória
 *     sem aviso; deve-se usar `SENSORS_EVT_ITEM_SIZE`.
 *  3. Ler o contador do Hall e zerá-lo em dois passos perde o pulso que
 *     chegar entre eles; por isso a coleta é atômica.
 *  4. Variável compartilhada com ISR exige `portMUX` ou operação atômica.
 *  5. `ESP_LOGx` não deve ser usado dentro da ISR (lento e com trava).
 *  6. Armar a interrupção antes de a fila existir faz a primeira borda
 *     chegar a uma ISR sem destino.
 *  7. O nível lido na ISR pode ser ruído; a task deve reler o pino.
 *  8. Janela anti-ressalto maior que o menor período real do Hall faz a ISR
 *     descartar pulsos verdadeiros em alta velocidade.
 *  9. Desinstalar o serviço de ISR de GPIO no deinit afetaria outros
 *     módulos que o utilizam.
 * 10. Sem a remoção dos handlers no deinit, a ISR continuaria apontando
 *     para estado que deixou de existir.
 * 11. Testar com o módulo conectado em laço de retorno coloca dois
 *     circuitos a acionar o mesmo pino.
 * ============================================================================
 */
