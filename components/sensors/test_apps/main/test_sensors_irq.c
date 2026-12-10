/*
 * ============================================================================
 *  test_sensors_irq.c  -  Testes do módulo de interrupção (freio/botão/Hall)
 * ============================================================================
 *  GRUPOS
 *    [logica]  sensors_janela_aceita (pura).
 *    [irq]     LOOPBACK: o próprio teste "aperta o botão" acionando o pino
 *              como SAÍDA. A ISR é disparada de verdade, sem sensor.
 *              ⚠ DESCONECTE os módulos dos GPIOs 25, 26 e 27 antes: o teste
 *              coloca tensão nesses pinos e brigaria com o módulo.
 *    [lab]     exigem os módulos ligados e interação humana.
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

#define TAG_LOGICA  "[sensors][logica]"
#define TAG_IRQ     "[sensors][irq]"
#define TAG_LAB     "[sensors][lab]"

/* Constantes de teste */
#define FILA_PROF           8
#define FILA_PROF_PEQUENA   2
#define ESPERA_EVENTO_MS    100      /* teto para a ISR+fila entregarem   */
#define ESPERA_ASSENTAR_MS  100      /* > maior janela (20 ms): descarta ruído do isolamento */
#define MARGEM_TICKS        2        /* folga além da janela, em ticks     */
#define PULSOS_HALL         5
#define REPETICOES_RUIDO    6
#define EVENTOS_ENVIADOS    6        /* para o teste de fila cheia         */
#define LAB_JANELA_MS       8000

/* Níveis elétricos conforme a polaridade configurada */
#define NIVEL_FREIO_ATIVO    (SENS_FREIO_ATIVO_ALTO ? 1 : 0)
#define NIVEL_FREIO_OCIOSO   (SENS_FREIO_ATIVO_ALTO ? 0 : 1)
#define NIVEL_BOTAO_ATIVO    (SENS_BOTAO_ATIVO_ALTO ? 1 : 0)
#define NIVEL_BOTAO_OCIOSO   (SENS_BOTAO_ATIVO_ALTO ? 0 : 1)
/* Hall: o pulso real é "ocioso -> outro -> ocioso"; conta UMA borda por ciclo
 * qualquer que seja o tipo de borda configurado. */
#define NIVEL_HALL_OCIOSO    (SENS_HALL_BORDA_DESCIDA ? 1 : 0)
#define NIVEL_HALL_OUTRO     (SENS_HALL_BORDA_DESCIDA ? 0 : 1)

static QueueHandle_t s_fila = NULL;

void irq_teste_encerrar(void)
{
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    (void)sensors_irq_deinit();
    esp_log_level_set("sensors_irq", ESP_LOG_INFO);
    if (s_fila != NULL) {
        vQueueDelete(s_fila);
        s_fila = NULL;
    }
}

/* Cria a fila e inicializa o módulo. */
static void irq_preparar(UBaseType_t prof)
{
    s_fila = xQueueCreate(prof, SENSORS_EVT_ITEM_SIZE);
    TEST_ASSERT_NOT_NULL(s_fila);
    ASSERT_ESP_OK(sensors_irq_init(s_fila, s_fila));
}

/* Espera o tempo de uma janela + folga, bloqueando (sem busy-wait). */
static void esperar_fora_da_janela(int janela_ms)
{
    vTaskDelay(pdMS_TO_TICKS(janela_ms) + MARGEM_TICKS);
}

/* Aciona os pinos como saída (loopback) e deixa tudo em repouso. Colocar o
 * pino num nível pode gerar uma borda espúria: por isso esperamos as janelas
 * passarem e ESVAZIAMOS fila e contador antes do teste de verdade. */
static void irq_isolar_pinos(void)
{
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

static bool receber_evento(sensors_evt_t *evt, int espera_ms)
{
    return xQueueReceive(s_fila, evt, pdMS_TO_TICKS(espera_ms)) == pdTRUE;
}

/* ============================================================================
 *  [logica] sensors_janela_aceita
 * ========================================================================== */

TEST_CASE("janela: primeira borda (ultimo < 0) e sempre aceita", TAG_LOGICA)
{
    TEST_ASSERT_TRUE(sensors_janela_aceita(-1, 0, 20000));
}

TEST_CASE("janela: borda dentro da janela e rejeitada", TAG_LOGICA)
{
    TEST_ASSERT_FALSE(sensors_janela_aceita(1000000, 1010000, 20000));   /* 10 ms < 20 ms */
}

TEST_CASE("janela: borda exatamente na janela e aceita (limite)", TAG_LOGICA)
{
    TEST_ASSERT_TRUE(sensors_janela_aceita(1000000, 1020000, 20000));    /* 20 ms == 20 ms */
}

TEST_CASE("janela: borda 1 us antes do limite e rejeitada", TAG_LOGICA)
{
    TEST_ASSERT_FALSE(sensors_janela_aceita(1000000, 1019999, 20000));
}

TEST_CASE("janela: janela zero aceita qualquer borda", TAG_LOGICA)
{
    TEST_ASSERT_TRUE(sensors_janela_aceita(1000000, 1000000, 0));
}

TEST_CASE("janela: relogio que voltou (agora < ultimo) e rejeitado", TAG_LOGICA)
{
    TEST_ASSERT_FALSE(sensors_janela_aceita(2000000, 1000000, 20000));
}

/* ============================================================================
 *  [irq] ciclo de vida
 * ========================================================================== */

TEST_CASE("irq_init com fila do freio NULL retorna INVALID_ARG", TAG_IRQ)
{
    s_fila = xQueueCreate(FILA_PROF, SENSORS_EVT_ITEM_SIZE);
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_irq_init(NULL, s_fila));
}

TEST_CASE("irq_init com fila do botao NULL retorna INVALID_ARG", TAG_IRQ)
{
    s_fila = xQueueCreate(FILA_PROF, SENSORS_EVT_ITEM_SIZE);
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    ASSERT_ESP(ESP_ERR_INVALID_ARG, sensors_irq_init(s_fila, NULL));
}

TEST_CASE("irq_init duplo retorna INVALID_STATE", TAG_IRQ)
{
    irq_preparar(FILA_PROF);
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_irq_init(s_fila, s_fila));
}

TEST_CASE("irq_deinit sem init retorna INVALID_STATE", TAG_IRQ)
{
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_irq_deinit());
}

TEST_CASE("irq_deinit seguido de init permite reinicializar", TAG_IRQ)
{
    irq_preparar(FILA_PROF);
    ASSERT_ESP_OK(sensors_irq_deinit());
    ASSERT_ESP_OK(sensors_irq_init(s_fila, s_fila));
}

TEST_CASE("leituras antes do irq_init retornam INVALID_STATE", TAG_IRQ)
{
    esp_log_level_set("sensors_irq", ESP_LOG_NONE);
    bool b = false;
    uint32_t n = 0;
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_freio_acionado(&b));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_botao_pressionado(&b));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_hall_pulsos_coletar(&n));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, sensors_eventos_perdidos_obter(&n));
}

TEST_CASE("ponteiros NULL nas leituras retornam INVALID_ARG", TAG_IRQ)
{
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

TEST_CASE("freio: apertar gera um evento FREIO com ativo=true", TAG_IRQ)
{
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

TEST_CASE("freio: soltar gera um segundo evento com ativo=false", TAG_IRQ)
{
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

TEST_CASE("freio: ressaltos dentro da janela geram UM evento so", TAG_IRQ)
{
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();

    /* Simula um contato quicando: várias bordas em microssegundos. */
    for (int i = 0; i < REPETICOES_RUIDO; i++) {
        ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_FREIO,
                        (i % 2 == 0) ? NIVEL_FREIO_ATIVO : NIVEL_FREIO_OCIOSO));
    }
    vTaskDelay(pdMS_TO_TICKS(ESPERA_EVENTO_MS));
    TEST_ASSERT_EQUAL_UINT(1, uxQueueMessagesWaiting(s_fila));
}

TEST_CASE("freio_acionado reflete o nivel real do pino", TAG_IRQ)
{
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();
    bool acionado = true;

    ASSERT_ESP_OK(sensors_freio_acionado(&acionado));
    TEST_ASSERT_FALSE(acionado);                                         /* ocioso */
    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_FREIO, NIVEL_FREIO_ATIVO));
    ASSERT_ESP_OK(sensors_freio_acionado(&acionado));
    TEST_ASSERT_TRUE(acionado);
}

TEST_CASE("botao: apertar gera evento BOTAO (e nao FREIO)", TAG_IRQ)
{
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();
    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_BOTAO, NIVEL_BOTAO_ATIVO));

    sensors_evt_t evt;
    TEST_ASSERT_TRUE(receber_evento(&evt, ESPERA_EVENTO_MS));
    TEST_ASSERT_EQUAL(SENSORS_EVT_BOTAO, evt.tipo);
    TEST_ASSERT_EQUAL_UINT(0, uxQueueMessagesWaiting(s_fila));           /* nenhum evento extra */
}

TEST_CASE("botao_pressionado reflete o nivel real do pino", TAG_IRQ)
{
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

/* Um pulso completo do ímã: ocioso -> outro -> ocioso. */
static void pulso_hall(void)
{
    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_HALL, NIVEL_HALL_OUTRO));
    vTaskDelay(MARGEM_TICKS);
    ESP_ERROR_CHECK(gpio_set_level(SENS_PIN_HALL, NIVEL_HALL_OCIOSO));
    esperar_fora_da_janela(CONFIG_BIKE_HALL_DEBOUNCE_MS);
}

TEST_CASE("hall: N pulsos espacados sao contados como N", TAG_IRQ)
{
    irq_preparar(FILA_PROF);
    irq_isolar_pinos();
    for (int i = 0; i < PULSOS_HALL; i++) {
        pulso_hall();
    }
    uint32_t pulsos = 0;
    ASSERT_ESP_OK(sensors_hall_pulsos_coletar(&pulsos));
    TEST_ASSERT_EQUAL_UINT32(PULSOS_HALL, pulsos);
}

TEST_CASE("hall: pulsos dentro da janela contam como um so (glitch)", TAG_IRQ)
{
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

TEST_CASE("hall: coletar zera o contador", TAG_IRQ)
{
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

TEST_CASE("fila cheia: eventos excedentes sao descartados e contados", TAG_IRQ)
{
    irq_preparar(FILA_PROF_PEQUENA);       /* cabe 2 */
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
 *  [lab] com os módulos conectados (NÃO use loopback aqui)
 * ========================================================================== */

TEST_CASE("LAB: freio em repouso deve ser false", TAG_LAB)
{
    irq_preparar(FILA_PROF);
    bool acionado = true;
    ASSERT_ESP_OK(sensors_freio_acionado(&acionado));
    TEST_ASSERT_FALSE_MESSAGE(acionado, "veio true em repouso: inverta BIKE_FREIO_ATIVO_ALTO ou confira a fiacao");
}

TEST_CASE("LAB: apertar o freio gera evento", TAG_LAB)
{
    irq_preparar(FILA_PROF);
    ESP_LOGW("lab", ">>> APERTE o freio dentro de %d s <<<", LAB_JANELA_MS / 1000);
    sensors_evt_t evt;
    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&evt, LAB_JANELA_MS), "nenhum evento: confira fiacao/GPIO/pull-up");
    TEST_ASSERT_EQUAL(SENSORS_EVT_FREIO, evt.tipo);
}

TEST_CASE("LAB: apertar o botao de assistencia gera evento", TAG_LAB)
{
    irq_preparar(FILA_PROF);
    ESP_LOGW("lab", ">>> APERTE o botao dentro de %d s <<<", LAB_JANELA_MS / 1000);
    sensors_evt_t evt;
    TEST_ASSERT_TRUE_MESSAGE(receber_evento(&evt, LAB_JANELA_MS), "nenhum evento: confira fiacao/GPIO/pull-up");
    TEST_ASSERT_EQUAL(SENSORS_EVT_BOTAO, evt.tipo);
}

TEST_CASE("LAB: passar o ima pelo Hall incrementa o contador", TAG_LAB)
{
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
 *  O QUE OBSERVAR AO RODAR
 * ============================================================================
 *  1. DESCONECTE os módulos dos GPIOs 25/26/27 e rode  [irq]  (16 testes).
 *     Esperado: só linhas I (init) e PASS; nenhum "E (" de sensors_irq.
 *  2. Rode  [logica]  (40 no total, com os 6 novos de janela).
 *  3. Reconecte os módulos e rode  [lab]  seguindo as mensagens ">>>".
 *     Se o teste de "freio em repouso" falhar: inverta BIKE_FREIO_ATIVO_ALTO.
 *     Se nada acontecer ao apertar: confira pull-up (BIKE_FREIO_PULLUP_INTERNO).
 *  4. Total do componente: 40 [logica] + 8 [hw] + 16 [irq] + 9 [lab] = 73.
 *
 * ============================================================================
 *  ARMADILHAS COMUNS
 * ============================================================================
 *  1. Usar xQueueSend (sem FromISR) ou mutex dentro da ISR: crash/assert.
 *  2. Fila criada com sizeof diferente do evento: memória corrompida em
 *     silêncio. Use SENSORS_EVT_ITEM_SIZE.
 *  3. Ler o contador do Hall e zerá-lo em dois passos: pulso perdido entre
 *     eles. Por isso existe "coletar" atômico.
 *  4. Variável compartilhada com ISR sem portMUX/atômico.
 *  5. ESP_LOGx dentro da ISR (lento e com lock).
 *  6. Armar a interrupção antes de a fila existir: a primeira borda cai numa
 *     ISR sem destino.
 *  7. Confiar no nível lido na ISR: pode ser ruído. Releia na task.
 *  8. Janela de debounce maior que o menor período real do Hall: a ISR
 *     descarta pulsos verdadeiros em alta velocidade.
 *  9. Desinstalar o serviço de ISR de GPIO no deinit: quebra outros módulos.
 * 10. Esquecer de remover os handlers no deinit: a ISR continua apontando
 *     para estado que não existe mais.
 * 11. Testar com o módulo conectado em loopback: dois drivers brigando no
 *     mesmo pino.
 *
 * ============================================================================
 *  EXERCÍCIO SUGERIDO
 * ============================================================================
 *  Torne o freio imune a gravações na flash: instale o serviço com
 *  ESP_INTR_FLAG_IRAM e marque com IRAM_ATTR a isr_entrada_digital E tudo
 *  que ela chama (sensors_janela_aceita, sensors_nivel_para_ativo). Responda:
 *  por que uma ISR em IRAM pode rodar enquanto a flash está sendo gravada, e
 *  uma em flash não? E por que uma função em flash chamada de dentro dela
 *  derrubaria o ganho?
 * ============================================================================
 */