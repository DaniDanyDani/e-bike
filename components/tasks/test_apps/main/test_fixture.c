/*
 * ============================================================================
 *  test_fixture.c  -  Montagem e desmontagem comuns aos testes do tasks
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    O Unity admite um único par `setUp`/`tearDown` por app de teste. Como as
 *    cinco tasks (Freio, Roda, Inclinação, Assistência e Telemetria) dividem
 *    o mesmo app, a montagem comum fica neste arquivo: filas, bike_state,
 *    actuators, sensors, sensors_irq e pinos em laço de retorno. Cada teste
 *    inicia apenas a task que exercita.
 *
 *  CONTEXTO
 *    Task principal do ESP-IDF (`main`), na qual o Unity executa `setUp`, o
 *    corpo do teste e `tearDown`, sequencialmente.
 *
 *  RECURSOS COMPARTILHADOS
 *    | Recurso          | Tipo         | Quem escreve            | Quem lê                      | Proteção        |
 *    |------------------|--------------|-------------------------|------------------------------|-----------------|
 *    | `g_q_isr_freio`  | fila         | `setUp`; `deletar_fila` | testes, ISR do freio, Freio  | sequencial (1)  |
 *    | `g_q_isr_botao`  | fila         | `setUp`; `deletar_fila` | testes, ISR do botão, Assist.| sequencial (1)  |
 *    | `g_q_eventos`    | fila         | `setUp`; `deletar_fila` | testes, Freio, Incl., Assist.| sequencial (1)  |
 *    | `g_q_telemetria` | fila         | `setUp`; `deletar_fila` | testes, Roda, Telemetria     | sequencial (1)  |
 *    | pinos de laço    | GPIO         | `setUp`; testes         | ISRs e tasks                 | sequencial (1)  |
 *    | níveis de log    | config. ESP  | `fixture_silenciar_...` | todas as tasks               | ESP-IDF         |
 *    (1) Identificadores e níveis ociosos alterados apenas pela task do Unity;
 *        o conteúdo das filas é protegido internamente pelo FreeRTOS.
 *
 *  INTERFACE
 *    test_fixture.h: `g_q_*`, `fixture_silenciar_modulos`,
 *    `fixture_desmontar_tudo`. O Unity chama `setUp` e `tearDown`.
 *
 *  PRECONDIÇÕES DE HARDWARE
 *    Laço de retorno (*loopback*): os pinos do freio (GPIO 27), do botão de
 *    assistência (GPIO 25), do Hall (GPIO 26) e da inclinação (GPIO 33),
 *    valores padrão do menuconfig, são configurados como entrada e saída
 *    (`GPIO_MODE_INPUT_OUTPUT`) e acionados pelos próprios testes. Os módulos
 *    ligados a esses pinos devem ser desconectados, assim como a carga do
 *    relé e do motor.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    Nenhuma função deste arquivo pode ser chamada de ISR.
 * ============================================================================
 */
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "unity.h"

#include "actuators.h"
#include "bike_state.h"
#include "sensors_irq.h"
#include "task_freio.h"
#include "task_roda.h"
#include "tasks_amostras.h"
#include "tasks_config.h"
#include "tasks_eventos.h"
#include "test_fixture.h"

#include "sensors.h"
#include "task_inclinacao.h"

#include "task_assistencia.h"
#include "task_telemetria.h"
/*
 * Pinos em laço de retorno e respectivos níveis de repouso. O nível ocioso
 * segue a polaridade configurada no menuconfig (sensors/Kconfig.projbuild),
 * para que a colocação do pino em repouso não represente acionamento.
 */
/* Botão de assistência: ocioso em 0 se ativo-alto; em 1 se ativo-baixo. */
#define PIN_BOTAO  ((gpio_num_t)CONFIG_BIKE_GPIO_BOTAO_ASSIST)
#ifdef CONFIG_BIKE_BOTAO_ATIVO_ALTO
#define NIVEL_BOTAO_OCIOSO   0
#else
#define NIVEL_BOTAO_OCIOSO   1
#endif

/* Sensor de inclinação: ocioso em 0 se ativo-alto; em 1 se ativo-baixo. */
#define PIN_INCL   ((gpio_num_t)CONFIG_BIKE_GPIO_INCLINACAO)
#ifdef CONFIG_BIKE_INCLINACAO_ATIVO_ALTO
#define NIVEL_INCL_OCIOSO   0
#else
#define NIVEL_INCL_OCIOSO   1
#endif

/*
 * Filas compartilhadas com os arquivos de teste (declaradas em
 * test_fixture.h). Criadas em `setUp`, excluídas em `fixture_desmontar_tudo`
 * e mantidas em NULL entre os testes. Acesso apenas pela task do Unity
 * (identificadores) e pelo FreeRTOS (conteúdo).
 */
QueueHandle_t g_q_isr_freio  = NULL;
QueueHandle_t g_q_isr_botao  = NULL;
QueueHandle_t g_q_eventos    = NULL;
QueueHandle_t g_q_telemetria = NULL;


/* Freio: ocioso em 0 se ativo-alto; em 1 se ativo-baixo.
 * Hall: ocioso em 1 se a borda contada for a de descida; em 0 caso contrário. */
#define PIN_FREIO   ((gpio_num_t)CONFIG_BIKE_GPIO_FREIO)
#define PIN_HALL    ((gpio_num_t)CONFIG_BIKE_GPIO_HALL)
#ifdef CONFIG_BIKE_FREIO_ATIVO_ALTO
#define NIVEL_FREIO_OCIOSO   0
#else
#define NIVEL_FREIO_OCIOSO   1
#endif
#ifdef CONFIG_BIKE_HALL_BORDA_DESCIDA
#define NIVEL_HALL_OCIOSO    1
#else
#define NIVEL_HALL_OCIOSO    0
#endif

/*
 * ESPERA_ASSENTAR_MS: espera (100 ms) após a colocação dos pinos em repouso,
 * maior que as janelas anti-ressalto padrão (20 ms no freio e no botão,
 * 10 ms no Hall), para que as bordas espúrias geradas pela reconfiguração
 * sejam processadas antes do esvaziamento das filas.
 * VELOCIDADE_INICIAL_KMH: velocidade publicada no bike_state ao final de
 * `setUp` (20,0 km/h), acima do mínimo para ligar o carregador
 * (`VELOCIDADE_MIN_REGEN_KMH`, 5 km/h) e abaixo do limite padrão de
 * assistência (`CONFIG_BIKE_ASSIST_VEL_LIMITE_KMH`, 25 km/h), de modo que
 * nenhum teste parta de velocidade nula sem o declarar.
 */
#define ESPERA_ASSENTAR_MS   100   /* > maior janela anti-ressalto (20 ms) */
#define VELOCIDADE_INICIAL_KMH 20.0f

/**
 * @brief Ajusta o nível de log de todos os módulos exercitados pelos testes.
 *
 * Usada para suprimir mensagens esperadas (avisos de descarte, erros de
 * caminhos de falha provocados pelo teste) e para restaurar o nível
 * informativo ao final da desmontagem.
 *
 * @param nivel Nível aplicado às etiquetas `task_freio`, `task_roda`,
 *              `sensors_irq`, `actuators`, `bike_state`, `task_inclinacao`,
 *              `sensors`, `task_assistencia` e `task_telemetria`.
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueante. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Configuração global de log do ESP-IDF (`esp_log_level_set`), consultada
 * por todas as tasks e módulos.
 *
 * @par Efeitos colaterais
 * Altera o nível de log das nove etiquetas até a próxima chamada.
 *
 * @par Chamada por
 * `test_fixture.c: fixture_desmontar_tudo`; test_task_assistencia.c,
 * test_task_freio.c, test_task_inclinacao.c, test_task_roda.c e
 * test_task_telemetria.c (corpo de testes de erro e de descarte).
 */
void fixture_silenciar_modulos(esp_log_level_t nivel) {
    esp_log_level_set("task_freio",  nivel);
    esp_log_level_set("task_roda",   nivel);
    esp_log_level_set("sensors_irq", nivel);
    esp_log_level_set("actuators",   nivel);
    esp_log_level_set("bike_state",  nivel);
    esp_log_level_set("task_inclinacao", nivel);
    esp_log_level_set("sensors",         nivel);
    esp_log_level_set("task_assistencia", nivel);
    esp_log_level_set("task_telemetria", nivel);
}

/**
 * @brief Exclui a fila indicada, se existir, e anula o identificador.
 *
 * @param q Endereço do identificador da fila (uma das `g_q_*`); não pode ser
 *          NULL. A fila foi alocada por `xQueueCreate` em `setUp` e é
 *          liberada aqui.
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueante. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - filas `g_q_*`: a exclusão pressupõe que nenhuma task ou ISR ainda as
 *   utilize (consulte a ordem em `fixture_desmontar_tudo`).
 *
 * @par Chamada por
 * `test_fixture.c: fixture_desmontar_tudo`.
 */
static void deletar_fila(QueueHandle_t *q) {
    if (*q != NULL) { vQueueDelete(*q); *q = NULL; }
}

/**
 * @brief Para as tasks, libera os módulos e exclui as filas.
 *
 * Executa duas passagens, com retornos ignorados (`(void)`), de modo que a
 * função seja segura com qualquer subconjunto de módulos ativo; chamadas
 * sobre módulos já parados retornam ESP_ERR_INVALID_STATE sem efeito.
 * Ordem efetivamente executada, transcrita do código:
 *
 *   Primeira passagem (log suprimido com `ESP_LOG_NONE`):
 *     1. `task_freio_stop`
 *     2. `task_roda_stop`
 *     3. `sensors_irq_deinit`
 *     4. `actuators_deinit`
 *     5. `bike_state_deinit`
 *     6. `task_telemetria_stop`
 *     7. `task_assistencia_stop`
 *     8. `task_freio_stop` (repetida; sem efeito)
 *     9. exclusão das filas `g_q_isr_freio`, `g_q_isr_botao`, `g_q_eventos`
 *        e `g_q_telemetria`
 *   Segunda passagem (log restaurado para `ESP_LOG_INFO`):
 *    10. `task_freio_stop`, `task_roda_stop` (repetidas; sem efeito)
 *    11. `task_inclinacao_stop` (única chamada desta task)
 *    12. `sensors_irq_deinit` (repetida)
 *    13. `sensors_deinit` (única chamada; libera o ADC1 e o pino)
 *    14. `actuators_deinit` (repetida)
 *
 * A ordem não corresponde ao inverso da montagem: `actuators_deinit` e
 * `bike_state_deinit` precedem a parada das Tasks Telemetria e Assistência,
 * e a Task Inclinação só é parada após a exclusão de `g_q_eventos` e a
 * liberação do bike_state. Essa ordem é mantida como está e registrada como
 * suspeita no relatório do componente.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante enquanto cada `*_stop` aguarda o semáforo de
 * parada da respectiva task. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - filas `g_q_*`: excluídas por `deletar_fila`.
 * - bike_state (exclusão mútua, *mutex*, interna): liberado por
 *   `bike_state_deinit`.
 * - motor, alerta e relé (actuators), ISRs e ADC (sensors): liberados pelos
 *   respectivos `deinit`.
 * - níveis de log: alterados por `fixture_silenciar_modulos`.
 *
 * @par Efeitos colaterais
 * Na segunda passagem, com log em nível informativo, as chamadas repetidas
 * podem emitir avisos de "deinit chamado sem init" dos módulos já liberados.
 *
 * @par Chamada por
 * `test_fixture.c: setUp` e `test_fixture.c: tearDown`.
 */
void fixture_desmontar_tudo(void) {
    fixture_silenciar_modulos(ESP_LOG_NONE);
    (void)task_freio_stop();
    (void)task_roda_stop();
    (void)sensors_irq_deinit();
    (void)actuators_deinit();
    (void)bike_state_deinit();
    (void)task_telemetria_stop();
    (void)task_assistencia_stop();
    (void)task_freio_stop();
    deletar_fila(&g_q_isr_freio);
    deletar_fila(&g_q_isr_botao);
    deletar_fila(&g_q_eventos);
    deletar_fila(&g_q_telemetria);
    fixture_silenciar_modulos(ESP_LOG_INFO);
    (void)task_freio_stop();
    (void)task_roda_stop();
    (void)task_inclinacao_stop();     /* única parada da Task Inclinação */
    (void)sensors_irq_deinit();
    (void)sensors_deinit();           /* libera o ADC1 e o pino do termistor */
    (void)actuators_deinit();
}

/**
 * @brief Montagem executada pelo Unity antes de cada `TEST_CASE`.
 *
 * Ordem de montagem, transcrita do código:
 *   1. `fixture_desmontar_tudo` (garante partida limpa mesmo após falha do
 *      teste anterior);
 *   2. criação das quatro filas (`FILA_FREIO_ISR_LEN` e `FILA_BOTAO_ISR_LEN`
 *      com `SENSORS_EVT_ITEM_SIZE`; `FILA_EVENTOS_LEN` com
 *      `EVENTO_ITEM_SIZE`; `FILA_TELEMETRIA_LEN` com
 *      `AMOSTRA_RODA_ITEM_SIZE`), com verificação de não nulidade;
 *   3. `bike_state_init`, `actuators_init`, `sensors_init` e
 *      `sensors_irq_init` (a mesma sequência de `main.c: app_main`);
 *   4. freio, Hall, inclinação e botão em laço de retorno, no nível ocioso;
 *   5. espera de `ESPERA_ASSENTAR_MS`, esvaziamento das filas das ISRs e
 *      descarte dos pulsos do Hall acumulados;
 *   6. publicação de `VELOCIDADE_INICIAL_KMH` no bike_state.
 * Nenhuma task é iniciada aqui.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante por cerca de `ESPERA_ASSENTAR_MS` (100 ms) mais
 * o tempo da desmontagem. Falhas abortam o teste (`TEST_ASSERT`) ou
 * reiniciam a placa (`ESP_ERROR_CHECK`).
 *
 * @par Recursos compartilhados
 * - filas `g_q_*`: criadas aqui.
 * - bike_state, actuators, sensors, sensors_irq: inicializados aqui.
 * - pinos de laço de retorno: reconfigurados como entrada e saída.
 *
 * @par Efeitos colaterais
 * GPIO (direção e nível dos quatro pinos); log informativo dos `init`.
 *
 * @par Chamada por
 * Unity (`unity_run_menu`), antes de cada `TEST_CASE`.
 */
void setUp(void) {
    fixture_desmontar_tudo();

    /* Ordem de inicialização (a mesma de `app_main`): filas e estado antes
     * das ISRs e das tasks. */
    g_q_isr_freio  = xQueueCreate(FILA_FREIO_ISR_LEN, SENSORS_EVT_ITEM_SIZE);
    g_q_isr_botao  = xQueueCreate(FILA_BOTAO_ISR_LEN, SENSORS_EVT_ITEM_SIZE);
    g_q_eventos    = xQueueCreate(FILA_EVENTOS_LEN, EVENTO_ITEM_SIZE);
    g_q_telemetria = xQueueCreate(FILA_TELEMETRIA_LEN, AMOSTRA_RODA_ITEM_SIZE);
    TEST_ASSERT_NOT_NULL(g_q_isr_freio);
    TEST_ASSERT_NOT_NULL(g_q_isr_botao);
    TEST_ASSERT_NOT_NULL(g_q_eventos);
    TEST_ASSERT_NOT_NULL(g_q_telemetria);

    ESP_ERROR_CHECK(bike_state_init());
    ESP_ERROR_CHECK(actuators_init());
    ESP_ERROR_CHECK(sensors_init());
    ESP_ERROR_CHECK(sensors_irq_init(g_q_isr_freio, g_q_isr_botao));

    /* Laço de retorno: freio, Hall, inclinação e botão como entrada e saída,
     * em repouso. A reconfiguração pode gerar uma borda espúria; por isso
     * aguarda-se o término das janelas anti-ressalto e esvaziam-se as filas
     * das ISRs e o contador do Hall. */
    ESP_ERROR_CHECK(gpio_set_direction(PIN_FREIO, GPIO_MODE_INPUT_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(PIN_FREIO, NIVEL_FREIO_OCIOSO));
    ESP_ERROR_CHECK(gpio_set_direction(PIN_HALL, GPIO_MODE_INPUT_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(PIN_HALL, NIVEL_HALL_OCIOSO));
    ESP_ERROR_CHECK(gpio_set_direction(PIN_INCL, GPIO_MODE_INPUT_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(PIN_INCL, NIVEL_INCL_OCIOSO));
    ESP_ERROR_CHECK(gpio_set_direction(PIN_BOTAO, GPIO_MODE_INPUT_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(PIN_BOTAO, NIVEL_BOTAO_OCIOSO));
    vTaskDelay(pdMS_TO_TICKS(ESPERA_ASSENTAR_MS));
    xQueueReset(g_q_isr_freio);
    xQueueReset(g_q_isr_botao);
    uint32_t lixo = 0;
    ESP_ERROR_CHECK(sensors_hall_pulsos_coletar(&lixo));

    ESP_ERROR_CHECK(bike_state_set_velocidade(VELOCIDADE_INICIAL_KMH, 0));
}

/**
 * @brief Desmontagem executada pelo Unity após cada `TEST_CASE`.
 *
 * Delega integralmente a `fixture_desmontar_tudo`, cuja ordem está
 * documentada acima.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante enquanto as tasks terminam.
 *
 * @par Recursos compartilhados
 * Os mesmos de `fixture_desmontar_tudo`.
 *
 * @par Chamada por
 * Unity (`unity_run_menu`), após cada `TEST_CASE`, inclusive em falha.
 */
void tearDown(void) {
    fixture_desmontar_tudo();
}
