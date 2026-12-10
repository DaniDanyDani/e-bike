/*
 * ============================================================================
 *  main.c  -  Integração: ordem de inicialização do sistema da e-bike
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Único módulo que conhece todos os componentes (`bike_state`,
 *    `actuators`, `sensors`, `tasks`). Cria as quatro filas (*queues*) do
 *    sistema, inicializa os componentes na ordem exigida pelas dependências
 *    entre eles e cria as cinco tasks. Não contém lógica de controle: cada
 *    decisão reside em um componente com testes próprios (`test_apps/`).
 *    Opcionalmente, permanece em execução como supervisor e imprime um
 *    bloco de diagnóstico periódico.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    `app_main`, chamada pela task principal do ESP-IDF (`main_task`, em
 *    components/freertos/app_startup.c do ESP-IDF), com prioridade
 *    `ESP_TASK_MAIN_PRIO` (= 1, igual à da Task Telemetria) e pilha de
 *    `CONFIG_ESP_MAIN_TASK_STACK_SIZE` bytes (padrão do ESP-IDF: 3584).
 *    Com `CONFIG_BIKE_DIAGNOSTICO_PERIODO_S` > 0, `app_main` não retorna e
 *    passa a executar o laço de diagnóstico; com 0, retorna após criar as
 *    tasks, e `main_task` é então removida pelo próprio ESP-IDF
 *    (`vTaskDelete`). Nenhuma ISR é implementada neste arquivo.
 *
 *  MAPA DE COMUNICAÇÃO
 *    ISR do freio  --q_isr_freio-->  Task Freio  --q_eventos-->  Task Assistência
 *    ISR do botão  --q_isr_botao---------------------------->  Task Assistência
 *    Task Inclinação ------------q_eventos----------------->  Task Assistência
 *    ISR do Hall --(contador)--> Task Roda --q_telemetria--> Task Telemetria
 *    Todas as tasks <--> bike_state (exclusão mútua, *mutex*)
 *    Motor e alerta: somente a Task Assistência. Relé do carregador:
 *    somente a Task Freio (dono único de cada atuador).
 *
 *  PRIORIDADES (`PRIO_*`, tasks_config.h)
 *    Freio 4 > Roda 3 = Assistência 3 > Inclinação 2 > Telemetria 1.
 *    A task principal (`app_main`, supervisor do diagnóstico) executa com
 *    prioridade 1.
 *
 *  RECURSOS COMPARTILHADOS DO SISTEMA (obtidos por busca no código)
 *  +---------------------+----------------------+------------------------------+------------------------------+--------------------------------+
 *  | Recurso             | Tipo                 | Produtor / quem escreve      | Consumidor / quem lê         | Proteção                       |
 *  +---------------------+----------------------+------------------------------+------------------------------+--------------------------------+
 *  | `q_isr_freio`       | fila estática,       | ISR `isr_entrada_digital`    | Task Freio (`xQueueReceive`, | primitiva do FreeRTOS; envio   |
 *  | (main.c)            | 4 itens              | do freio (sensors_irq.c,     | `xQueueReset`)               | da ISR sem bloqueio; descarte  |
 *  |                     | `sensors_evt_t`      | `xQueueSendFromISR`)         |                              | contado em `s_perdidos`        |
 *  | `q_isr_botao`       | fila estática,       | ISR `isr_entrada_digital`    | Task Assistência             | idem                           |
 *  | (main.c)            | 4 itens              | do botão (sensors_irq.c)     | (`xQueueReceive`, timeout 0) |                                |
 *  |                     | `sensors_evt_t`      |                              |                              |                                |
 *  | `q_eventos`         | fila estática,       | Task Freio, Task Inclinação  | Task Assistência             | primitiva do FreeRTOS; envio   |
 *  | (main.c)            | 8 itens `evento_t`   | (`xQueueSend`, timeout 0)    | (`xQueueReceive`)            | sem bloqueio; descarte contado |
 *  |                     |                      |                              |                              | nas estatísticas do produtor   |
 *  | `q_telemetria`      | fila estática,       | Task Roda (`xQueueSend`,     | Task Telemetria              | idem                           |
 *  | (main.c)            | 4 itens              | timeout 0)                   | (`xQueueReceive`, timeout 0) |                                |
 *  |                     | `amostra_roda_t`     |                              |                              |                                |
 *  | estado da bicicleta | `estado_bicicleta_t` | Freio (freio, carregador,    | Freio, Assistência e         | *mutex* estático `s_mutex`     |
 *  | (bike_state.c)      |                      | frenagens), Roda             | Telemetria                   | (bike_state.c), timeout de     |
 *  |                     |                      | (velocidade), Inclinação,    | (`bike_state_snapshot`)      | `BIKE_STATE_TIMEOUT_MS`        |
 *  |                     |                      | Assistência (assistência,    |                              | (20 ms)                        |
 *  |                     |                      | temperatura)                 |                              |                                |
 *  | contador do Hall    | `uint32_t` static    | ISR `isr_hall`               | Task Roda                    | seção crítica `s_mux`          |
 *  | `s_hall_pulsos`     |                      |                              | (`sensors_hall_pulsos_       | (`portMUX`) de sensors_irq.c   |
 *  | (sensors_irq.c)     |                      |                              | coletar`, lê e zera)         |                                |
 *  | `s_perdidos`        | `uint32_t` static    | ISR `isr_entrada_digital`    | `imprimir_diagnostico`       | seção crítica `s_mux`          |
 *  | (sensors_irq.c)     |                      | (fila cheia)                 | (`sensors_eventos_perdidos_  | (`portMUX`) de sensors_irq.c   |
 *  |                     |                      |                              | obter`)                      |                                |
 *  | `s_stats` de cada   | `task_*_stats_t`     | a própria task;              | `imprimir_diagnostico`       | seção crítica `s_mux`          |
 *  | task (task_*.c)     | static               | `task_*_start` (zera)        | (`task_*_stats_obter`)       | (`portMUX`) de cada task_*.c   |
 *  | `s_handle` de cada  | `TaskHandle_t`       | `task_*_start`,              | `imprimir_diagnostico`       | seção crítica `s_mux`          |
 *  | task (task_*.c)     | static               | `task_*_stop`                | (`task_*_stack_livre_bytes`) | (`portMUX`) de cada task_*.c   |
 *  | motor PWM e alerta  | periférico LEDC e    | somente Task Assistência     | Task Assistência             | dono único; `s_mux` (`portMUX`)|
 *  | (actuators.c)       | GPIO                 | (e `task_assistencia_start`) | (`actuators_motor_get_`      | de actuators.c para o estado   |
 *  |                     |                      |                              | `duty_pct`)                  | interno                        |
 *  | relé do carregador  | GPIO                 | somente Task Freio           | Task Freio (`actuators_      | dono único                     |
 *  | (actuators.c)       |                      |                              | carregador_esta_ligado`)     |                                |
 *  | `s_buf_*`,          | buffers static       | FreeRTOS (internamente, via  | FreeRTOS                     | acessados apenas pela API de   |
 *  | `s_ctl_*` (main.c)  | (main.c)             | API de fila)                 |                              | fila; nunca diretamente        |
 *  +---------------------+----------------------+------------------------------+------------------------------+--------------------------------+
 *    Os quatro identificadores de fila são variáveis locais de `app_main`;
 *    os componentes recebem cópias (`sensors_irq_init` e as estruturas
 *    `task_*_cfg_t`, copiadas pelos respectivos `task_*_start`). As
 *    estruturas de controle e os buffers são `static` e existem durante
 *    toda a execução, de modo que as filas permanecem válidas mesmo se
 *    `app_main` retornar.
 *
 *  ORDEM DE INICIALIZAÇÃO E JUSTIFICATIVA (cada passo depende dos anteriores)
 *    1. Filas       : as ISRs e as tasks recebem os identificadores na
 *                     inicialização e passam a enviar para elas; as filas
 *                     precisam existir antes de qualquer produtor.
 *    2. bike_state  : cria o *mutex* do estado compartilhado, usado por todas
 *                     as tasks; precisa existir antes da criação delas. As
 *                     ISRs não acessam o bike_state.
 *    3. actuators   : configura GPIO e PWM e leva os atuadores ao estado
 *                     seguro (motor a 0 %, relé desligado, alerta
 *                     desligado) antes que qualquer task possa comandá-los.
 *    4. sensors     : configura o GPIO da inclinação e o ADC1 (temperatura),
 *                     lidos por consulta periódica (*polling*) pelas tasks.
 *    5. sensors_irq : instala as interrupções do freio, do botão e do Hall
 *                     somente depois que as filas e o estado existem; uma
 *                     borda anterior a isso não teria fila de destino.
 *    6. Tasks       : da mais crítica para a menos crítica (Freio,
 *                     Assistência, Roda, Inclinação, Telemetria), de modo
 *                     que a proteção (freio e corte do motor) esteja ativa
 *                     antes das funções auxiliares.
 *    Qualquer falha em um passo aborta a partida (`ESP_ERROR_CHECK` chama
 *    `abort()`; com `CONFIG_ESP_SYSTEM_PANIC_PRINT_REBOOT`, o sistema
 *    imprime o erro e reinicia). Não existe partida parcial.
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    - bike_state : `bike_state_init`.
 *    - actuators  : `actuators_init`; `CONFIG_BIKE_GPIO_*` dos atuadores.
 *    - sensors    : `sensors_init`, `sensors_irq_init`,
 *                   `sensors_eventos_perdidos_obter`, `SENSORS_EVT_ITEM_SIZE`;
 *                   `CONFIG_BIKE_GPIO_*` dos sensores.
 *    - tasks      : `task_*_start`, `task_*_stats_obter`,
 *                   `task_*_stack_livre_bytes`, `FILA_*_LEN`,
 *                   `EVENTO_ITEM_SIZE`, `AMOSTRA_RODA_ITEM_SIZE`,
 *                   `ASSIST_PROTECAO_TERMICA`.
 *    - ESP-IDF    : `esp_get_free_heap_size`, `esp_get_minimum_free_heap_size`.
 *    - Kconfig    : `CONFIG_BIKE_DIAGNOSTICO_PERIODO_S` (main/Kconfig.projbuild).
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - Nenhuma função deste arquivo pode ser chamada de ISR.
 *    - `app_main` deve ser executada uma única vez (as inicializações
 *      devolvem `ESP_ERR_INVALID_STATE` na segunda chamada, o que abortaria).
 *    - O laço de diagnóstico bloqueia em `vTaskDelay` (sem espera ativa,
 *      *busy-wait*).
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

/* ---------------------------------------------------------------------------
 * Etiquetas de log. `TAG` ("main") identifica os marcos da partida; `TAG_DIAG`
 * ("diag") identifica o bloco de diagnóstico periódico, o que permite
 * filtrá-lo no console. Constantes: somente leitura, sem necessidade de
 * proteção.
 *
 * Justificativa dos níveis de log deste arquivo:
 *   ESP_LOGI : marcos da partida ("iniciando", "pronta") e o diagnóstico
 *              periódico; informação esperada em operação normal.
 *   ESP_LOGE : falha na criação de uma fila, emitida imediatamente antes do
 *              `abort()`, para que a causa fique registrada no console.
 * ------------------------------------------------------------------------- */
static const char *TAG      = "main";
static const char *TAG_DIAG = "diag";

/* ---------------------------------------------------------------------------
 * Conferência de pinos entre componentes, em tempo de compilação.
 *
 * Cada componente confere os próprios pinos entre si (actuators e sensors);
 * este arquivo, único que enxerga ambos, confere cada pino de atuador
 * contra cada pino de sensor. Um GPIO repetido no menuconfig impede a
 * compilação, em vez de manifestar-se como comportamento anômalo na
 * bancada.
 *
 * `PINOS_DIFERENTES(a, b)`: `_Static_assert` que falha se `a` = `b`; a
 *   mensagem cita os dois símbolos de Kconfig envolvidos.
 * `CONFERE_ATUADOR(pino_atuador)`: confere um pino de atuador contra os
 *   cinco pinos de sensor (inclinação, NTC, freio, botão de assistência e
 *   Hall). Aplicada aos três atuadores (relé, motor, alerta).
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
 * Filas com alocação estática: buffers de armazenamento (`s_buf_*`) e
 * estruturas de controle (`s_ctl_*`) das quatro filas.
 *
 * Justificativa de projeto: uma fila (*queue*) do FreeRTOS copia cada item
 * para um buffer interno, desacoplando produtor e consumidor sem variável
 * compartilhada. `xQueueCreate` (alocação dinâmica) obtém a memória do
 * *heap* e pode devolver NULL quando o *heap* está fragmentado, por exemplo
 * após longo tempo de operação. `xQueueCreateStatic` usa os buffers abaixo,
 * reservados em tempo de compilação: a criação não falha por falta de
 * memória e o consumo aparece no mapa de memória. Custo: o tamanho é fixo
 * no código.
 *
 * Tamanhos, em itens (valores e justificativa completa em tasks_config.h):
 *   q_isr_freio  `FILA_FREIO_ISR_LEN` = 4 : a janela anti-ressalto do freio
 *                (`CONFIG_BIKE_FREIO_DEBOUNCE_MS`, padrão 20 ms) limita a
 *                chegada a cerca de um evento a cada 20 ms.
 *   q_isr_botao  `FILA_BOTAO_ISR_LEN` = 4 : mesmo cálculo, com a janela do
 *                botão (`CONFIG_BIKE_BOTAO_DEBOUNCE_MS`, padrão 20 ms).
 *   q_eventos    `FILA_EVENTOS_LEN` = 8   : dois produtores (Task Freio e
 *                Task Inclinação).
 *   q_telemetria `FILA_TELEMETRIA_LEN` = 4 : a Task Roda produz 2 amostras/s
 *                e a Task Telemetria esvazia a fila uma vez por segundo.
 *
 * Quem escreve e quem lê: somente o FreeRTOS, por meio da API de fila
 * (criação em `app_main`; envio e recepção pelos produtores e consumidores
 * listados no cabeçalho). Nenhum código acessa estes buffers diretamente.
 * ------------------------------------------------------------------------- */
static uint8_t       s_buf_isr_freio [FILA_FREIO_ISR_LEN * SENSORS_EVT_ITEM_SIZE];
static StaticQueue_t s_ctl_isr_freio;
static uint8_t       s_buf_isr_botao [FILA_BOTAO_ISR_LEN * SENSORS_EVT_ITEM_SIZE];
static StaticQueue_t s_ctl_isr_botao;
static uint8_t       s_buf_eventos   [FILA_EVENTOS_LEN * EVENTO_ITEM_SIZE];
static StaticQueue_t s_ctl_eventos;
static uint8_t       s_buf_telemetria[FILA_TELEMETRIA_LEN * AMOSTRA_RODA_ITEM_SIZE];
static StaticQueue_t s_ctl_telemetria;

/**
 * @brief Aborta a partida (e reinicia o sistema) se o ponteiro recebido for NULL.
 *
 * Usada para validar os identificadores devolvidos por `xQueueCreateStatic`.
 * Em caso de NULL, registra o nome do objeto e força `ESP_ERROR_CHECK(ESP_FAIL)`,
 * que chama `abort()`.
 *
 * @param ponteiro Ponteiro a verificar (não é desreferenciado; pertence ao chamador).
 * @param nome     Nome do objeto, em ASCII, usado na mensagem de erro (literal; pertence ao chamador).
 *
 * @par Contexto de execução
 * Task principal (`app_main`), na partida. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Efeitos colaterais
 * Com `ponteiro` NULL: `ESP_LOGE` ("falha ao criar ...", causa registrada
 * antes do aborto) e `abort()` via `ESP_ERROR_CHECK`, com reinício do sistema.
 *
 * @par Chamada por
 * `main.c: app_main` (passo 1, uma vez por fila; contexto: task principal).
 */
static void exigir(const void *ponteiro, const char *nome) {
    if (ponteiro == NULL) {
        ESP_LOGE(TAG, "falha ao criar %s", nome);
        ESP_ERROR_CHECK(ESP_FAIL);
    }
}

/* ============================================================================
 *  Diagnóstico periódico
 * ========================================================================== */

/**
 * @brief Imprime o bloco de diagnóstico: estatísticas de cada task, eventos perdidos nas ISRs e uso do heap.
 *
 * Coleta as estatísticas das cinco tasks, o contador de eventos perdidos
 * das ISRs e os indicadores do *heap*, e emite seis linhas com a etiqueta
 * "diag". Campos impressos e origem de cada um:
 *
 * Linha "freio" (`task_freio_stats_obter`, `task_freio_stats_t`):
 *   - `frenagens`  : `frenagens`, transições para "freio acionado".
 *   - `descartes`  : `eventos_descartados`, eventos não enviados por
 *                    `q_eventos` cheia.
 *   - `falhas`     : `falhas`, erros de sensor, atuador ou estado.
 *   - `pilha_livre`: `task_freio_stack_livre_bytes`, menor sobra de pilha
 *                    já observada, em bytes (`uxTaskGetStackHighWaterMark`).
 *   O campo `reavaliacoes` não é impresso.
 * Linha "roda" (`task_roda_stats_obter`, `task_roda_stats_t`):
 *   - `ciclos`, `atrasados` (`ciclos_atrasados`: ciclos em que
 *     `xTaskDelayUntil` não precisou esperar), `implausiveis`
 *     (`leituras_implausiveis`: amostras acima de
 *     `VELOCIDADE_MAX_PLAUSIVEL_KMH`, 80 km/h), `descartes`
 *     (`amostras_descartadas`: `q_telemetria` cheia), `falhas` (erros de
 *     sensor ou de estado) e `pilha_livre` (`task_roda_stack_livre_bytes`).
 *   Os campos `t_primeiro_us`, `t_ultimo_us` e `desvio_max_us` não são
 *   impressos.
 * Linha "inclinacao" (`task_inclinacao_stats_obter`):
 *   - `ciclos`, `atrasados` (`ciclos_atrasados`), `transicoes` (mudanças de
 *     estado confirmadas), `descartes` (`eventos_descartados`: `q_eventos`
 *     cheia), `falhas` (leituras ou gravações que falharam) e
 *     `pilha_livre` (`task_inclinacao_stack_livre_bytes`).
 * Linha "assistencia" (`task_assistencia_stats_obter`):
 *   - `ciclos`, `atrasados` (`ciclos_atrasados`: ciclo iniciado depois do
 *     instante previsto), `eventos` (`eventos_recebidos`: eventos de Freio e
 *     Inclinação consumidos de `q_eventos`), `botao` (`eventos_botao`:
 *     eventos da ISR do botão esvaziados de `q_isr_botao`), `falhas` (erros
 *     de estado, de atuador e de leitura do botão) e `pilha_livre`
 *     (`task_assistencia_stack_livre_bytes`).
 * Linha "telemetria" (`task_telemetria_stats_obter`):
 *   - `ciclos`, `atrasados` (`ciclos_atrasados`), `linhas`
 *     (`linhas_enviadas`: linhas entregues ao escritor), `descartadas`
 *     (`linhas_descartadas`: linha maior que `TELEMETRIA_LINHA_MAX`),
 *     `falhas` (ciclos sem estado disponível) e `pilha_livre`
 *     (`task_telemetria_stack_livre_bytes`).
 *   O campo `amostras_consumidas` não é impresso.
 * Última linha:
 *   - `isr_perdidos`: `sensors_eventos_perdidos_obter` (`s_perdidos` de
 *     sensors_irq.c), total de eventos do freio e do botão descartados pela
 *     ISR por fila cheia (`q_isr_freio` ou `q_isr_botao`).
 *   - `heap_livre` : `esp_get_free_heap_size`, *heap* livre atual, em bytes.
 *   - `heap_minimo`: `esp_get_minimum_free_heap_size`, menor *heap* livre
 *     desde a partida, em bytes.
 *
 * Valores esperados em operação normal: `atrasados`, `descartes`,
 * `descartadas`, `falhas` e `isr_perdidos` nulos e `heap_livre` estável
 * entre relatórios (com alocação estática, nenhum componente aloca em laço).
 *
 * @par Contexto de execução
 * Task principal (`app_main`, prioridade 1), a cada
 * `CONFIG_BIKE_DIAGNOSTICO_PERIODO_S` segundos. Não bloqueia além das
 * seções críticas curtas das funções chamadas e da escrita do log na UART
 * do console. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`) de cada task_*.c: tomado por `task_*_stats_obter`
 *   (cópia de `s_stats`) e por `task_*_stack_livre_bytes` (leitura de
 *   `s_handle`). `s_stats` é escrito pela própria task e zerado por
 *   `task_*_start`; `s_handle` é escrito por `task_*_start` e `task_*_stop`.
 * - `s_mux` (`portMUX`) de sensors_irq.c: tomado por
 *   `sensors_eventos_perdidos_obter` para ler `s_perdidos`, incrementado
 *   por `isr_entrada_digital`.
 * - Nenhum *mutex* é tomado; as seções críticas são tomadas uma de cada
 *   vez, sem aninhamento.
 *
 * @par Efeitos colaterais
 * Seis linhas `ESP_LOGI` com a etiqueta "diag". Uma falha de leitura é
 * registrada por `ESP_ERROR_CHECK_WITHOUT_ABORT` (log de erro, sem
 * aborto): o diagnóstico nunca derruba o sistema.
 *
 * @par Chamada por
 * `main.c: app_main` (laço de supervisão, compilado somente com
 * `CONFIG_BIKE_DIAGNOSTICO_PERIODO_S` > 0; contexto: task principal).
 */
static void imprimir_diagnostico(void) {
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
    /* Com alocação estática, o heap livre deve permanecer estável ao longo
     * do tempo; uma queda contínua entre relatórios indica vazamento. */
    ESP_LOGI(TAG_DIAG, "isr_perdidos=%u heap_livre=%u heap_minimo=%u",
        (unsigned)perdidos_isr, (unsigned)esp_get_free_heap_size(),
        (unsigned)esp_get_minimum_free_heap_size());
}

/* ============================================================================
 *  Ponto de entrada
 * ========================================================================== */

/**
 * @brief Inicializa o sistema na ordem de dependência, cria as tasks e, opcionalmente, supervisiona o diagnóstico.
 *
 * Executa os seis passos descritos no cabeçalho deste arquivo. Cada passo
 * que pode falhar é verificado com `ESP_ERROR_CHECK`: qualquer erro imprime
 * o código, chama `abort()` e reinicia o sistema, sem partida parcial. As
 * estruturas de configuração das tasks são variáveis locais; cada
 * `task_*_start` copia a sua antes de retornar, de modo que podem deixar de
 * existir após o retorno de `app_main`. Campos com valor 0 ou NULL
 * selecionam o valor padrão da task (período, leitor de temperatura,
 * escritor da telemetria).
 *
 * Após a partida, com `CONFIG_BIKE_DIAGNOSTICO_PERIODO_S` > 0, executa um
 * laço infinito que bloqueia por `CONFIG_BIKE_DIAGNOSTICO_PERIODO_S` x
 * 1000 ms (`vTaskDelay`) e chama `imprimir_diagnostico`; com 0, registra
 * "diagnostico desligado; app_main retorna" e retorna (as tasks continuam).
 *
 * @par Contexto de execução
 * Task principal do ESP-IDF (`main_task`, prioridade 1). Na partida, não
 * bloqueia além das próprias inicializações; no laço de diagnóstico,
 * bloqueia em `vTaskDelay` (sem espera ativa). Executada uma única vez.
 * Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - Filas `q_isr_freio`, `q_isr_botao`, `q_eventos`, `q_telemetria`: criadas
 *   aqui sobre `s_buf_*` e `s_ctl_*`; produtores e consumidores conforme a
 *   tabela do cabeçalho.
 * - *mutex* `s_mutex` (bike_state.c): criado por `bike_state_init`; não é
 *   tomado aqui.
 * - Os demais recursos são acessados por meio das funções chamadas; ver a
 *   documentação de cada uma e `imprimir_diagnostico`.
 *
 * @par Efeitos colaterais
 * Configura GPIO, LEDC (PWM), ADC1 e interrupções; cria cinco tasks.
 * `ESP_LOGI` "e-bike: iniciando" e "e-bike: pronta (...)", esta com o
 * estado da proteção térmica (`ASSIST_PROTECAO_TERMICA`), por ser a
 * configuração que mais altera o comportamento em bancada.
 *
 * @par Chamada por
 * ESP-IDF: `main_task` (components/freertos/app_startup.c do ESP-IDF),
 * após a inicialização do sistema. Nenhuma chamada no código do projeto.
 */
void app_main(void) {
    ESP_LOGI(TAG, "e-bike: iniciando");

    /* --- 1) Filas (estáticas) ---------------------------------------------- */
    /* Pode falhar: `xQueueCreateStatic` devolve NULL somente com comprimento
     * nulo, estrutura de controle NULL ou buffer incompatível com o tamanho
     * do item (NULL com item não nulo, ou o inverso); com os buffers static
     * acima, nenhuma dessas condições ocorre, e não há dependência do heap.
     * Consequência: `exigir` registra o nome da fila e aborta. */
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
    /* Pode falhar: ESP_ERR_INVALID_STATE se o módulo já estiver
     * inicializado; ESP_FAIL se a criação do mutex falhar. Consequência:
     * aborto, pois nenhuma task funciona sem o estado compartilhado. */
    ESP_ERROR_CHECK(bike_state_init());

    /* --- 3) Atuadores: estado seguro ANTES de tudo ------------------------- */
    /* Pode falhar: ESP_ERR_INVALID_STATE se já inicializado; erro do driver
     * GPIO (por exemplo, ESP_ERR_INVALID_ARG para pino inválido) ou do LEDC
     * (ESP_FAIL se a combinação frequência x resolução for inviável).
     * Consequência: aborto, pois sem atuadores em estado seguro não há
     * sistema. */
    ESP_ERROR_CHECK(actuators_init());

    /* --- 4) Sensores por polling ------------------------------------------- */
    /* Pode falhar: ESP_ERR_INVALID_STATE se já inicializado;
     * ESP_ERR_NOT_FOUND se o pino não for de ADC ou se o ADC1 já estiver
     * reservado; ESP_ERR_INVALID_ARG se o pino pertencer ao ADC2; erro do
     * driver GPIO/ADC ou da calibração. Consequência: aborto. */
    ESP_ERROR_CHECK(sensors_init());

    /* --- 5) Interrupções (armadas só agora) -------------------------------- */
    /* Pode falhar: ESP_ERR_INVALID_ARG se alguma fila for NULL;
     * ESP_ERR_INVALID_STATE se já inicializado; erro do driver GPIO na
     * instalação do serviço de ISR (ESP_ERR_NOT_FOUND sem interrupção livre,
     * ESP_ERR_NO_MEM sem memória). Consequência: aborto. */
    ESP_ERROR_CHECK(sensors_irq_init(q_isr_freio, q_isr_botao));

    /* --- 6) Tasks: da mais crítica para a menos ---------------------------- */
    /* Cada `task_*_start` pode falhar com ESP_ERR_INVALID_ARG (configuração
     * ou fila inválida) ou ESP_ERR_INVALID_STATE (task já em execução); a
     * criação é estática e não depende do heap. Consequência: aborto. */

    /* Freio (prio 4): relé do carregador e aviso à Assistência. */
    const task_freio_cfg_t cfg_freio = { .fila_freio_isr = q_isr_freio, .fila_eventos = q_eventos };
    ESP_ERROR_CHECK(task_freio_start(&cfg_freio));

    /* Assistência (prio 3): dona do motor e do alerta. O `start` leva motor
     * e alerta ao estado seguro novamente antes de criar a task. Zeros e
     * NULL selecionam os padrões: `ASSIST_PERIODO_MS`, `sensors_temperatura_ler`
     * e `ASSIST_TEMP_PERIODO_MS`. */
    const task_assistencia_cfg_t cfg_assist = {
        .fila_eventos = q_eventos, .fila_botao = q_isr_botao,
        .periodo_ms = 0, .leitor_temperatura = NULL, .temp_periodo_ms = 0,
    };
    ESP_ERROR_CHECK(task_assistencia_start(&cfg_assist));

    /* Roda (prio 3): coleta os pulsos do Hall (depende do passo 5, que
     * instala a ISR do Hall). Período padrão `RODA_PERIODO_MS`; sem gancho
     * de teste. */
    const task_roda_cfg_t cfg_roda = { .fila_telemetria = q_telemetria, .periodo_ms = 0, .gancho_ciclo = NULL };
    ESP_ERROR_CHECK(task_roda_start(&cfg_roda));

    /* Inclinação (prio 2): período padrão `INCLINACAO_PERIODO_MS`. */
    const task_inclinacao_cfg_t cfg_incl = { .fila_eventos = q_eventos, .periodo_ms = 0 };
    ESP_ERROR_CHECK(task_inclinacao_start(&cfg_incl));

    /* Telemetria (prio 1): a última; escritor NULL seleciona o console
     * (UART0); período padrão `TELEMETRIA_PERIODO_MS`. */
    const task_telemetria_cfg_t cfg_tel = {
        .fila_telemetria = q_telemetria, .periodo_ms = 0, .escritor = NULL, .escritor_ctx = NULL,
    };
    ESP_ERROR_CHECK(task_telemetria_start(&cfg_tel));

    ESP_LOGI(TAG, "e-bike: pronta (assistencia %s)",
        ASSIST_PROTECAO_TERMICA ? "com protecao termica" : "SEM protecao termica (bancada)");

#if CONFIG_BIKE_DIAGNOSTICO_PERIODO_S > 0
    /* `app_main` torna-se o supervisor: bloqueia (sem espera ativa) e
     * imprime o diagnóstico. O período é relativo (`vTaskDelay`): o tempo de
     * impressão soma-se ao intervalo, o que é aceitável para diagnóstico. */
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(CONFIG_BIKE_DIAGNOSTICO_PERIODO_S * 1000U));
        imprimir_diagnostico();
    }
#else
    /* O retorno de `app_main` é permitido no ESP-IDF: `main_task` é
     * removida e as tasks criadas continuam em execução. */
    ESP_LOGI(TAG, "diagnostico desligado; app_main retorna");
#endif
}

/*
 * ============================================================================
 *  COMPORTAMENTO ESPERADO EM EXECUÇÃO
 * ============================================================================
 *  1. Na partida, uma linha de cada módulo, na ordem de inicialização:
 *        I main: e-bike: iniciando
 *        I bike_state: inicializado ...
 *        I actuators: inicializado: rele=GPIO23 ... alerta=GPIO21
 *        I sensors: inicializado ...
 *        I sensors_irq: inicializado: freio=GPIO27 botao=GPIO25 hall=GPIO26 ...
 *        I task_freio / task_assistencia / task_roda / task_inclinacao /
 *          task_telemetria: iniciada (prio ...)
 *        I main: e-bike: pronta (...)
 *     Os números de GPIO citados correspondem aos padrões do menuconfig.
 *  2. A cada segundo (`TELEMETRIA_PERIODO_MS`), uma linha
 *     "TEL t=... vel=... n=..." (telemetria).
 *  3. A cada `CONFIG_BIKE_DIAGNOSTICO_PERIODO_S` segundos (padrão 10 s), o
 *     bloco "diag". Valores normais: atrasados=0, descartes=0, falhas=0 e
 *     heap_livre estável entre relatórios.
 *  4. Sem o sensor de temperatura e com `BIKE_TEMP_PROTECAO`=y, a Task
 *     Assistência registra "sensor de temperatura invalido" e o motor não
 *     liga (regra 6). Trata-se do comportamento seguro.
 *
 * ============================================================================
 *  RESTRIÇÕES E CUIDADOS DE USO
 * ============================================================================
 *  1. Instalar as ISRs antes de criar as filas ou o estado faz com que a
 *     primeira borda não tenha destino.
 *  2. Criar tasks antes de `actuators_init` permite que uma task comande um
 *     atuador ainda não configurado.
 *  3. Filas criadas dinamicamente após a ativação de Wi-Fi ou MQTT podem
 *     falhar em campo, pela fragmentação do heap.
 *  4. Ignorar o retorno das inicializações deixa o sistema parcialmente
 *     operante; por isso todas são verificadas com `ESP_ERROR_CHECK`.
 *  5. Lógica de controle colocada neste arquivo deixa de ser testável: as
 *     decisões pertencem aos componentes.
 *  6. Com o sensor de temperatura desconectado e a proteção térmica ativa,
 *     o motor permanece bloqueado; não se trata de defeito, e sim da regra
 *     6 da tabela de intertravamento (task_assistencia.c).
 *  7. Uma queda do heap livre a cada relatório indica vazamento (alocação
 *     em laço). Com a alocação estática adotada, o valor deve ser constante.
 *  8. Dois módulos escrevendo no mesmo atuador violam a regra de dono único.
 * ============================================================================
 */
