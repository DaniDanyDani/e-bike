/*
 * ============================================================================
 *  main.c  -  Integração: ordem de inicialização do sistema da e-bike
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *  --------------------
 *  Único lugar que conhece TODOS os módulos. Cria as filas, inicializa na
 *  ordem certa e liga as tasks. NÃO tem lógica de controle: cada decisão
 *  mora em um módulo já testado.
 *
 *  MAPA DE COMUNICAÇÃO
 *  -------------------
 *    ISR freio  --q_isr_freio-->  Task Freio  --q_eventos-->  Task Assistência
 *    ISR botão  --q_isr_botao------------------------------>  Task Assistência
 *    Task Inclinação ------------q_eventos----------------->  Task Assistência
 *    ISR Hall --(contador)--> Task Roda --q_telemetria--> Task Telemetria
 *    Todas as tasks <--> bike_state (mutex)
 *    Motor: só a Assistência.  Carregador: só a Freio.
 *
 *  PRIORIDADES (tasks_config.h): Freio 4 > Roda 3 = Assistência 3 >
 *  Inclinação 2 > Telemetria 1.
 *
 *  ORDEM DE INICIALIZAÇÃO (cada passo depende dos anteriores)
 *  ----------------------------------------------------------
 *   1. Filas        : ISRs e tasks enviam para elas; precisam existir antes.
 *   2. bike_state   : o MUTEX precisa existir antes das ISRs e das tasks.
 *   3. actuators    : estado SEGURO (motor 0, relé desligado) antes que
 *                     qualquer coisa possa comandá-los.
 *   4. sensors      : ADC e pino da inclinação.
 *   5. sensors_irq  : só ARMA as interrupções depois de filas e estado
 *                     existirem; uma borda antes disso cairia numa ISR sem
 *                     destino.
 *   6. Tasks        : da mais para a menos crítica.
 * ============================================================================
 */

#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "sdkconfig.h"

#include "actuators.h"
#include "bike_state.h"
#include "sensors.h"
#include "sensors_irq.h"
#include "task_assistencia.h"
#include "task_freio.h"
#include "task_inclinacao.h"
#include "task_roda.h"
#include "task_telemetria.h"
#include "tasks_amostras.h"
#include "tasks_config.h"
#include "tasks_eventos.h"

/* Níveis de log: LOGI = marcos da partida e o diagnóstico periódico;
 * LOGE = falha de partida (logo antes do abort). */
static const char *TAG      = "main";
static const char *TAG_DIAG = "diag";

/* ---------------------------------------------------------------------------
 * Conferência de pinos ENTRE componentes, em tempo de compilação.
 * Cada componente já confere os seus entre si; aqui conferimos atuadores x
 * sensores. Um GPIO repetido no menuconfig falha a compilação, em vez de
 * aparecer como comportamento estranho na bancada.
 * ------------------------------------------------------------------------- */
#define PINOS_DIFERENTES(a, b) _Static_assert((a) != (b), "GPIO repetido entre componentes: " #a " e " #b)
#define CONFERE_ATUADOR(pino_atuador)                                                \
    PINOS_DIFERENTES(pino_atuador, CONFIG_BIKE_GPIO_INCLINACAO);                     \
    PINOS_DIFERENTES(pino_atuador, CONFIG_BIKE_GPIO_NTC_ADC);                        \
    PINOS_DIFERENTES(pino_atuador, CONFIG_BIKE_GPIO_FREIO);                          \
    PINOS_DIFERENTES(pino_atuador, CONFIG_BIKE_GPIO_BOTAO_ASSIST);                   \
    PINOS_DIFERENTES(pino_atuador, CONFIG_BIKE_GPIO_HALL)
CONFERE_ATUADOR(CONFIG_BIKE_GPIO_RELE_CARREGADOR);
CONFERE_ATUADOR(CONFIG_BIKE_GPIO_MOTOR_PWM);
CONFERE_ATUADOR(CONFIG_BIKE_GPIO_ALERTA);

/* ---------------------------------------------------------------------------
 * FILAS COM ALOCAÇÃO ESTÁTICA
 *
 * xQueueCreate (dinâmica) pega a memória do heap e pode devolver NULL com o
 * heap fragmentado, depois de dias ligado. xQueueCreateStatic usa os buffers
 * abaixo, reservados na compilação: a criação não falha por falta de memória
 * e o consumo aparece no mapa de memória. Custo: o tamanho fica fixo no código.
 *
 * Tamanhos (justificativa completa em tasks_config.h):
 *   q_isr_freio  4  : a janela de 20 ms limita a ~1 evento a cada 20 ms.
 *   q_isr_botao  4  : idem.
 *   q_eventos    8  : três produtores (Freio, Inclinação, botão futuro).
 *   q_telemetria 4  : a Roda produz 2/s; a Telemetria esvazia 1 vez/s.
 * ------------------------------------------------------------------------- */
static uint8_t       s_buf_isr_freio [FILA_FREIO_ISR_LEN * SENSORS_EVT_ITEM_SIZE];
static StaticQueue_t s_ctl_isr_freio;
static uint8_t       s_buf_isr_botao [FILA_BOTAO_ISR_LEN * SENSORS_EVT_ITEM_SIZE];
static StaticQueue_t s_ctl_isr_botao;
static uint8_t       s_buf_eventos   [FILA_EVENTOS_LEN * EVENTO_ITEM_SIZE];
static StaticQueue_t s_ctl_eventos;
static uint8_t       s_buf_telemetria[FILA_TELEMETRIA_LEN * AMOSTRA_RODA_ITEM_SIZE];
static StaticQueue_t s_ctl_telemetria;

/* Aborta (reinicia) se o ponteiro for NULL. */
static void exigir(const void *ponteiro, const char *nome)
{
    if (ponteiro == NULL) {
        ESP_LOGE(TAG, "falha ao criar %s", nome);
        ESP_ERROR_CHECK(ESP_FAIL);
    }
}

/* ============================================================================
 *  Diagnóstico periódico
 * ========================================================================== */

static void imprimir_diagnostico(void)
{
    task_freio_stats_t        f;
    task_roda_stats_t         r;
    task_inclinacao_stats_t   i;
    task_assistencia_stats_t  a;
    task_telemetria_stats_t   t;
    uint32_t perdidos_isr = 0;

    /* Leituras de diagnóstico: um erro aqui não deve derrubar o sistema. */
    ESP_ERROR_CHECK_WITHOUT_ABORT(task_freio_stats_obter(&f));
    ESP_ERROR_CHECK_WITHOUT_ABORT(task_roda_stats_obter(&r));
    ESP_ERROR_CHECK_WITHOUT_ABORT(task_inclinacao_stats_obter(&i));
    ESP_ERROR_CHECK_WITHOUT_ABORT(task_assistencia_stats_obter(&a));
    ESP_ERROR_CHECK_WITHOUT_ABORT(task_telemetria_stats_obter(&t));
    ESP_ERROR_CHECK_WITHOUT_ABORT(sensors_eventos_perdidos_obter(&perdidos_isr));

    ESP_LOGI(TAG_DIAG, "freio       frenagens=%u descartes=%u falhas=%u pilha_livre=%u",
             (unsigned)f.frenagens, (unsigned)f.eventos_descartados, (unsigned)f.falhas,
             (unsigned)task_freio_stack_livre_bytes());
    ESP_LOGI(TAG_DIAG, "roda        ciclos=%u atrasados=%u implausiveis=%u descartes=%u falhas=%u pilha_livre=%u",
             (unsigned)r.ciclos, (unsigned)r.ciclos_atrasados, (unsigned)r.leituras_implausiveis,
             (unsigned)r.amostras_descartadas, (unsigned)r.falhas, (unsigned)task_roda_stack_livre_bytes());
    ESP_LOGI(TAG_DIAG, "inclinacao  ciclos=%u atrasados=%u transicoes=%u descartes=%u falhas=%u pilha_livre=%u",
             (unsigned)i.ciclos, (unsigned)i.ciclos_atrasados, (unsigned)i.transicoes,
             (unsigned)i.eventos_descartados, (unsigned)i.falhas, (unsigned)task_inclinacao_stack_livre_bytes());
    ESP_LOGI(TAG_DIAG, "assistencia ciclos=%u atrasados=%u eventos=%u botao=%u falhas=%u pilha_livre=%u",
             (unsigned)a.ciclos, (unsigned)a.ciclos_atrasados, (unsigned)a.eventos_recebidos,
             (unsigned)a.eventos_botao, (unsigned)a.falhas, (unsigned)task_assistencia_stack_livre_bytes());
    ESP_LOGI(TAG_DIAG, "telemetria  ciclos=%u atrasados=%u linhas=%u descartadas=%u falhas=%u pilha_livre=%u",
             (unsigned)t.ciclos, (unsigned)t.ciclos_atrasados, (unsigned)t.linhas_enviadas,
             (unsigned)t.linhas_descartadas, (unsigned)t.falhas, (unsigned)task_telemetria_stack_livre_bytes());
    /* Heap: com alocação estática ele deve ficar ESTÁVEL ao longo do tempo. */
    ESP_LOGI(TAG_DIAG, "isr_perdidos=%u heap_livre=%u heap_minimo=%u",
             (unsigned)perdidos_isr, (unsigned)esp_get_free_heap_size(),
             (unsigned)esp_get_minimum_free_heap_size());
}

/* ============================================================================
 *  Ponto de entrada
 * ========================================================================== */

void app_main(void)
{
    ESP_LOGI(TAG, "e-bike: iniciando");

    /* --- 1) Filas (estáticas) ---------------------------------------------- */
    /* Só devolve NULL se algum buffer for NULL: não há como faltar heap. */
    const QueueHandle_t q_isr_freio  = xQueueCreateStatic(FILA_FREIO_ISR_LEN, SENSORS_EVT_ITEM_SIZE,
                                                          s_buf_isr_freio, &s_ctl_isr_freio);
    const QueueHandle_t q_isr_botao  = xQueueCreateStatic(FILA_BOTAO_ISR_LEN, SENSORS_EVT_ITEM_SIZE,
                                                          s_buf_isr_botao, &s_ctl_isr_botao);
    const QueueHandle_t q_eventos    = xQueueCreateStatic(FILA_EVENTOS_LEN, EVENTO_ITEM_SIZE,
                                                          s_buf_eventos, &s_ctl_eventos);
    const QueueHandle_t q_telemetria = xQueueCreateStatic(FILA_TELEMETRIA_LEN, AMOSTRA_RODA_ITEM_SIZE,
                                                          s_buf_telemetria, &s_ctl_telemetria);
    exigir(q_isr_freio,  "q_isr_freio");
    exigir(q_isr_botao,  "q_isr_botao");
    exigir(q_eventos,    "q_eventos");
    exigir(q_telemetria, "q_telemetria");

    /* --- 2) Estado compartilhado (cria o MUTEX) ---------------------------- */
    /* Pode falhar: ESP_ERR_INVALID_STATE se chamado duas vezes. */
    ESP_ERROR_CHECK(bike_state_init());

    /* --- 3) Atuadores: estado seguro ANTES de tudo ------------------------- */
    /* Pode falhar: erro de GPIO (pino inválido) ou do LEDC (frequência x
     * resolução). Falhar aqui aborta: sem atuadores seguros não há sistema. */
    ESP_ERROR_CHECK(actuators_init());

    /* --- 4) Sensores por polling ------------------------------------------- */
    /* Pode falhar: ADC1 já reservado (ESP_ERR_NOT_FOUND) ou calibração. */
    ESP_ERROR_CHECK(sensors_init());

    /* --- 5) Interrupções (armadas só agora) -------------------------------- */
    /* Pode falhar: sem interrupção livre (ESP_ERR_NOT_FOUND) ou sem memória. */
    ESP_ERROR_CHECK(sensors_irq_init(q_isr_freio, q_isr_botao));

    /* --- 6) Tasks: da mais crítica para a menos ---------------------------- */

    /* Freio (prio 4): relé do carregador e aviso à Assistência. */
    const task_freio_cfg_t cfg_freio = { .fila_freio_isr = q_isr_freio, .fila_eventos = q_eventos };
    ESP_ERROR_CHECK(task_freio_start(&cfg_freio));

    /* Assistência (prio 3): dona do motor. O start leva motor e alerta a
     * zero de novo; zeros em campos significam "usar o padrão". */
    const task_assistencia_cfg_t cfg_assist = {
        .fila_eventos = q_eventos, .fila_botao = q_isr_botao,
        .periodo_ms = 0, .leitor_temperatura = NULL, .temp_periodo_ms = 0,
    };
    ESP_ERROR_CHECK(task_assistencia_start(&cfg_assist));

    /* Roda (prio 3): coleta os pulsos do Hall (precisa do passo 5). */
    const task_roda_cfg_t cfg_roda = { .fila_telemetria = q_telemetria, .periodo_ms = 0, .gancho_ciclo = NULL };
    ESP_ERROR_CHECK(task_roda_start(&cfg_roda));

    /* Inclinação (prio 2). */
    const task_inclinacao_cfg_t cfg_incl = { .fila_eventos = q_eventos, .periodo_ms = 0 };
    ESP_ERROR_CHECK(task_inclinacao_start(&cfg_incl));

    /* Telemetria (prio 1): a última, escrevendo no console (escritor NULL). */
    const task_telemetria_cfg_t cfg_tel = {
        .fila_telemetria = q_telemetria, .periodo_ms = 0, .escritor = NULL, .escritor_ctx = NULL,
    };
    ESP_ERROR_CHECK(task_telemetria_start(&cfg_tel));

    ESP_LOGI(TAG, "e-bike: pronta (assistencia %s)",
             ASSIST_PROTECAO_TERMICA ? "com protecao termica" : "SEM protecao termica (bancada)");

#if CONFIG_BIKE_DIAGNOSTICO_PERIODO_S > 0
    /* app_main vira o supervisor: dorme (bloqueado, sem busy-wait) e imprime o
     * diagnóstico. Sem isto, app_main poderia simplesmente retornar. */
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(CONFIG_BIKE_DIAGNOSTICO_PERIODO_S * 1000U));
        imprimir_diagnostico();
    }
#else
    /* Retornar de app_main é permitido: as tasks continuam. */
    ESP_LOGI(TAG, "diagnostico desligado; app_main retorna");
#endif
}

/*
 * ============================================================================
 *  O QUE OBSERVAR AO RODAR
 * ============================================================================
 *  1. Na partida, uma linha de cada módulo, na ORDEM do projeto:
 *        I main: e-bike: iniciando
 *        I bike_state: inicializado ...
 *        I actuators: inicializado: rele=GPIO23 ... alerta=GPIO21
 *        I sensors: inicializado ...
 *        I sensors_irq: inicializado: freio=GPIO27 botao=GPIO25 hall=GPIO26 ...
 *        I task_freio / task_assistencia / task_roda / task_inclinacao /
 *          task_telemetria: iniciada (prio ...)
 *        I main: e-bike: pronta (...)
 *  2. A cada segundo: uma linha "TEL t=... vel=... n=..." (a telemetria).
 *  3. A cada 10 s: o bloco "diag". Normais: atrasados=0, descartes=0,
 *     falhas=0, heap_livre ESTÁVEL entre relatórios.
 *  4. Sem o termistor e com BIKE_TEMP_PROTECAO=y: "sensor de temperatura
 *     invalido" e o motor não liga. É o comportamento seguro.
 *
 * ============================================================================
 *  ARMADILHAS COMUNS
 * ============================================================================
 *  1. Iniciar as ISRs antes das filas ou do estado: a primeira borda cai num
 *     destino inexistente.
 *  2. Iniciar tasks antes de actuators_init: a task comanda um atuador sem
 *     configuração.
 *  3. Criar filas dinâmicas depois de ligar o Wi-Fi/MQTT: o heap fragmenta e a
 *     criação pode falhar em campo.
 *  4. Ignorar o retorno das inicializações: o sistema segue "meio vivo".
 *  5. Colocar lógica de controle no main: ela deixa de ser testável.
 *  6. Deixar o termistor desconectado com a proteção ligada e achar que o
 *     motor "está com defeito". É a regra 6 da tabela.
 *  7. Ver o heap cair a cada relatório: sinal de vazamento (algo alocando em
 *     laço). Com a alocação estática aqui, deve ser constante.
 *  8. Dois módulos escrevendo no mesmo atuador: quebra o "dono único".
 *
 * ============================================================================
 *  EXERCÍCIO SUGERIDO
 * ============================================================================
 *  Registre a Task Freio e a Task Assistência no Task Watchdog
 *  (esp_task_wdt_add / esp_task_wdt_reset) com um prazo de 1 s, para que um
 *  travamento delas reinicie o sistema com os atuadores em estado seguro.
 *  Antes, extraia a sequência de partida deste arquivo para uma função
 *  sistema_iniciar() num componente com test_apps. Pergunta: por que o
 *  watchdog padrão (que só vigia as tasks IDLE) não detectaria uma
 *  Assistência travada num laço que bloqueia na fila?
 * ============================================================================
 */