/*
 * ============================================================================
 *  task_inclinacao.c  -  Implementação da Task Inclinação
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Detecta inclinação excessiva (queda) da bicicleta. Lê o sensor de
 *    esfera periodicamente, confirma a mudança por contagem de leituras
 *    iguais, publica o estado no bike_state e avisa a Task Assistência, que
 *    decide o corte do motor. Não comanda nenhum atuador.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Task `task_inclinacao` (prioridade `PRIO_INCLINACAO` = 2, pilha
 *    `STACK_INCLINACAO_BYTES` = 3072 bytes), com período fixo de
 *    `INCLINACAO_PERIODO_MS` (200 ms) via `xTaskDelayUntil`. As funções da
 *    API executam no contexto da task chamadora.
 *
 *  JUSTIFICATIVA DE PROJETO: CONSULTA PERIÓDICA (*POLLING*) E NÃO INTERRUPÇÃO
 *    - A chave de esfera ressalta por centenas de ms: uma interrupção por
 *      borda geraria rajadas sem utilidade, e a ISR teria de filtrá-las.
 *    - Não há exigência de tempo crítico: um atraso de cerca de 600 ms é
 *      aceitável.
 *    - Com leitura a cada 200 ms e confirmação por contagem, toda a lógica
 *      executa na task, sem as restrições de uma ISR.
 *    Critério adotado: interrupção para sinais rápidos e críticos (freio,
 *    Hall); consulta periódica para sinais lentos e tolerantes a atraso
 *    (inclinação, temperatura).
 *
 *  RECURSOS COMPARTILHADOS
 *  +----------------------+-------------------------+--------------------------------+---------------------------------+--------------------------------+
 *  | Recurso              | Tipo                    | Quem escreve                   | Quem lê                         | Proteção                       |
 *  +----------------------+-------------------------+--------------------------------+---------------------------------+--------------------------------+
 *  | `s_cfg.fila_eventos` | fila (*queue*) de       | `enviar_evento` (esta task);   | Task Assistência                | primitiva do FreeRTOS; envio   |
 *  |                      | `evento_t`              | Task Freio                     |                                 | sem bloqueio (timeout 0)       |
 *  | bike_state           | estado da bicicleta     | `task_inclinacao` (inclinada); | demais tasks                    | exclusão mútua (*mutex*) do    |
 *  |                      |                         | demais tasks                   |                                 | bike_state, timeout de 20 ms   |
 *  | `s_stats`            | `task_inclinacao_       | `stat_inc` e `task_inclinacao` | `task_inclinacao_stats_obter`   | seção crítica `s_mux`          |
 *  |                      | stats_t`                | (task); `start` (zera)         |                                 | (`portMUX`)                    |
 *  | `s_rodando`,         | `bool` static           | `task_inclinacao_start`,       | `parar_solicitado` (task),      | seção crítica `s_mux`          |
 *  | `s_parar`            |                         | `task_inclinacao_stop`         | `start`/`stop`                  |                                |
 *  | `s_handle`           | `TaskHandle_t` static   | `start`/`stop`                 | `task_inclinacao_stack_livre_   | seção crítica `s_mux`          |
 *  |                      |                         |                                | bytes`                          |                                |
 *  | `s_cfg`,             | static                  | `task_inclinacao_start` (antes | `task_inclinacao`,              | ordem: escritos antes de a     |
 *  | `s_periodo_ms`       |                         | de criar a task)               | `enviar_evento`, `stop`         | task existir                   |
 *  | `s_sem_fim`          | semáforo binário        | `task_inclinacao` (`give`)     | `task_inclinacao_stop` (`take`);| primitiva do FreeRTOS          |
 *  |                      | estático                |                                | `start` (esvazia)               |                                |
 *  +----------------------+-------------------------+--------------------------------+---------------------------------+--------------------------------+
 *    Atuadores: nenhum.
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    - sensors   : `sensors_inclinacao_ler_bruto`, `sensors_debounce_init`,
 *                  `sensors_debounce_passo`.
 *    - bike_state: `bike_state_set_inclinada`.
 *    - Fila de eventos: `EVT_INCLINACAO_PERIGOSA`, `EVT_INCLINACAO_NORMAL`.
 *    - Kconfig (componente sensors):
 *      `CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO`.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - As funções da API não podem ser chamadas de ISR.
 *    - A task nunca bloqueia no envio à fila de eventos (timeout 0).
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bike_state.h"
#include "sensors.h"
#include "task_inclinacao.h"
#include "tasks_config.h"
#include "tasks_eventos.h"

/* ---------------------------------------------------------------------------
 * Identificador (TAG) do módulo no sistema de log. Constante; somente
 * leitura. Usado também pela fixture de teste em `esp_log_level_set`.
 *
 * Níveis de log (justificativa):
 *   ESP_LOGI : mudança de estado confirmada e início da task (raros).
 *   ESP_LOGW : evento descartado por fila cheia e `start` duplicado.
 *   ESP_LOGE : falha de leitura, uma única vez por sequência de falhas (a
 *              5 Hz, registrar a cada ciclo inundaria o console); falha de
 *              escrita no bike_state; término fora do prazo.
 * ------------------------------------------------------------------------- */
static const char *TAG = "task_inclinacao";

/* `xTaskDelayUntil` exige período múltiplo do tique (ver task_roda.c). */
_Static_assert((INCLINACAO_PERIODO_MS % portTICK_PERIOD_MS) == 0U,
               "INCLINACAO_PERIODO_MS deve ser multiplo do periodo do tick");

/* ---------------------------------------------------------------------------
 * Alocação estática da task e do semáforo binário de parada (justificativa
 * de projeto em task_freio.c).
 *   `s_tcb`, `s_stack`: bloco de controle e pilha; reutilizados a cada
 *                       `start`, após a limpeza pela task IDLE.
 *   `s_sem_fim`       : criado no primeiro `start` e nunca destruído; dado
 *                       pela task ao sair, tomado por
 *                       `task_inclinacao_stop`, esvaziado por `start`.
 * ------------------------------------------------------------------------- */
static StaticTask_t s_tcb;
static StackType_t  s_stack[STACK_INCLINACAO_BYTES] __attribute__((aligned(portBYTE_ALIGNMENT)));
static StaticSemaphore_t s_sem_buf;
static SemaphoreHandle_t s_sem_fim = NULL;

/* ---------------------------------------------------------------------------
 * Estado de controle compartilhado entre a task e os chamadores da API
 * (mesma justificativa do `portMUX` da Task Freio).
 *   `s_mux`       : protege `s_rodando`, `s_parar`, `s_handle` e `s_stats`.
 *   `s_rodando`   : true entre `start` e o fim de `stop`.
 *   `s_parar`     : pedido de término; lido pela task em `parar_solicitado`.
 *   `s_handle`    : handle da task; lido por
 *                   `task_inclinacao_stack_livre_bytes`.
 *   `s_stats`     : contadores; escritos pela task, zerados por `start`,
 *                   copiados por `task_inclinacao_stats_obter`.
 *   `s_cfg`       : cópia da configuração; escrita por `start` antes de
 *                   criar a task, depois apenas lida.
 *   `s_periodo_ms`: período efetivo, em ms; escrito por `start` antes de
 *                   criar a task; lido pela task e por `stop` (prazo).
 * ------------------------------------------------------------------------- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool                    s_rodando = false;
static bool                    s_parar   = false;
static TaskHandle_t            s_handle  = NULL;
static task_inclinacao_stats_t s_stats;
static task_inclinacao_cfg_t   s_cfg;
static uint32_t                s_periodo_ms = INCLINACAO_PERIODO_MS;

/* ============================================================================
 *  Lógica pura
 * ========================================================================== */

/**
 * @brief Detecta mudança do estado confirmado e indica o evento correspondente.
 *
 * @param anterior Estado confirmado anterior.
 * @param atual    Estado confirmado atual.
 * @param evento   Destino (pertence ao chamador); não alterado se não houver
 *                 mudança ou se for NULL.
 * @return true se `anterior` != `atual` e `evento` não for NULL; nesse caso
 *         `*evento` recebe `EVT_INCLINACAO_PERIGOSA` (atual = true) ou
 *         `EVT_INCLINACAO_NORMAL` (atual = false).
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante (função pura).
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * task_inclinacao.c: `task_inclinacao` (contexto: task). Testes:
 * test_task_inclinacao.c (grupo `[logica]`).
 */
bool task_inclinacao_transicao(bool anterior, bool atual, evento_tipo_t *evento) {
    if (anterior == atual || evento == NULL) {
        return false;
    }
    *evento = atual ? EVT_INCLINACAO_PERIGOSA : EVT_INCLINACAO_NORMAL;
    return true;
}

/* ============================================================================
 *  Auxiliares
 * ========================================================================== */

/**
 * @brief Incrementa um contador de `s_stats` dentro da seção crítica.
 *
 * @param campo Endereço de um campo de `s_stats`.
 *
 * @par Contexto de execução
 * Task `task_inclinacao`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege `s_stats`, lido por
 *   `task_inclinacao_stats_obter` e zerado por `task_inclinacao_start`.
 *
 * @par Chamada por
 * task_inclinacao.c: `enviar_evento`, `task_inclinacao` (contexto: task).
 */
static void stat_inc(uint32_t *campo) {
    portENTER_CRITICAL(&s_mux);
    (*campo)++;
    portEXIT_CRITICAL(&s_mux);
}

/**
 * @brief Informa se `task_inclinacao_stop` solicitou o término da task.
 *
 * @return true se o término foi solicitado.
 *
 * @par Contexto de execução
 * Task `task_inclinacao`, a cada ciclo. Não bloqueia.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a leitura de `s_parar`.
 *
 * @par Chamada por
 * task_inclinacao.c: `task_inclinacao` (contexto: task).
 */
static bool parar_solicitado(void) {
    portENTER_CRITICAL(&s_mux);
    const bool p = s_parar;
    portEXIT_CRITICAL(&s_mux);
    return p;
}

/**
 * @brief Envia um evento à Task Assistência sem bloquear.
 *
 * Envio com timeout 0, pela mesma justificativa da Task Freio e da Task
 * Roda: uma task produtora não deve ficar retida pela consumidora. Com a
 * fila cheia, o evento é descartado, contado e registrado; o bike_state já
 * contém o estado correto, lido pela Assistência a cada ciclo.
 *
 * @param tipo `EVT_INCLINACAO_PERIGOSA` ou `EVT_INCLINACAO_NORMAL`.
 *
 * @par Contexto de execução
 * Task `task_inclinacao`. Não bloqueia.
 *
 * @par Recursos compartilhados
 * - fila `s_cfg.fila_eventos`: produtores Task Inclinação (aqui) e Task
 *   Freio; consumidor Task Assistência.
 * - `s_stats.eventos_descartados` via `stat_inc` (`s_mux`).
 *
 * @par Efeitos colaterais
 * `ESP_LOGW` quando o evento é descartado.
 *
 * @par Chamada por
 * task_inclinacao.c: `task_inclinacao` (contexto: task).
 */
static void enviar_evento(evento_tipo_t tipo) {
    const evento_t e = { .tipo = tipo, .t_us = esp_timer_get_time() };
    if (xQueueSend(s_cfg.fila_eventos, &e, 0) != pdTRUE) {
        stat_inc(&s_stats.eventos_descartados);
        ESP_LOGW(TAG, "fila de eventos cheia: evento %d descartado", (int)tipo);
    }
}

/* ============================================================================
 *  A task
 * ========================================================================== */

/**
 * @brief Corpo da Task Inclinação: lê, filtra e publica o estado de inclinação em período fixo.
 *
 * O filtro anti-ressalto e o estado confirmado anterior são variáveis
 * locais (sem globais), iniciados em "normal" (false). A cada ciclo:
 * (1) `xTaskDelayUntil`; (2) verifica o pedido de término; (3) contabiliza
 * o ciclo e o atraso sob `s_mux`; (4) lê o sensor; em falha, conta,
 * registra log apenas na primeira falha da sequência, mantém o estado e
 * passa ao ciclo seguinte; (5) aplica `sensors_debounce_passo` com
 * `CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO` leituras; (6) em
 * transição confirmada: atualiza o estado anterior, conta, grava no
 * bike_state antes do evento (o consumidor encontra o estado já
 * atualizado), registra log e envia o evento. Ao sair, dá `s_sem_fim` e
 * exclui a si mesma.
 *
 * @param arg Não utilizado (NULL).
 *
 * @par Contexto de execução
 * Task `task_inclinacao`, prioridade `PRIO_INCLINACAO` (2). Bloqueia em
 * `xTaskDelayUntil` e no mutex do bike_state (até 20 ms).
 *
 * @par Recursos compartilhados
 * - mutex do bike_state: tomado em `bike_state_set_inclinada`, somente na
 *   transição; nenhum outro mutex é mantido ao mesmo tempo.
 * - `s_stats` (`s_mux`): `ciclos` e `ciclos_atrasados` atualizados
 *   diretamente na seção crítica; demais via `stat_inc`.
 * - fila de eventos via `enviar_evento`; `s_parar`; `s_sem_fim`.
 * - GPIO do sensor de inclinação (leitura, via sensors).
 *
 * @par Efeitos colaterais
 * `ESP_LOGI` na transição; `ESP_LOGE` na primeira falha de leitura de uma
 * sequência e em falha de escrita no bike_state.
 *
 * @par Chamada por
 * Kernel do FreeRTOS, a partir de `xTaskCreateStatic` em
 * `task_inclinacao_start`.
 */
static void task_inclinacao(void *arg) {
    (void)arg;
    const TickType_t periodo_ticks = pdMS_TO_TICKS(s_periodo_ms);

    /* O estado do filtro é local a esta task (sem globais): nenhum outro
     * contexto o lê. */
    sensors_debounce_t filtro;
    sensors_debounce_init(&filtro, false);    /* inicia em "normal" */
    bool estavel_anterior = false;
    bool em_falha = false;
    TickType_t acordar = xTaskGetTickCount();

    for (;;) {
        /* Período fixo, sem deriva (justificativa em task_roda.c). */
        const BaseType_t esperou = xTaskDelayUntil(&acordar, periodo_ticks);
        if (parar_solicitado()) {
            break;
        }
        portENTER_CRITICAL(&s_mux);
        s_stats.ciclos++;
        if (esperou != pdTRUE) { s_stats.ciclos_atrasados++; }
        portEXIT_CRITICAL(&s_mux);

        bool bruto = false;
        if (sensors_inclinacao_ler_bruto(&bruto) != ESP_OK) {
            /* Sem leitura confiável: mantém o último estado e conta. */
            stat_inc(&s_stats.falhas);
            if (!em_falha) {
                ESP_LOGE(TAG, "falha ao ler o sensor de inclinacao (estado mantido)");
                em_falha = true;
            }
            continue;
        }
        em_falha = false;

        const bool estavel = sensors_debounce_passo(&filtro, bruto,
                                                    (uint8_t)CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO);

        evento_tipo_t ev;
        if (task_inclinacao_transicao(estavel_anterior, estavel, &ev)) {
            estavel_anterior = estavel;
            stat_inc(&s_stats.transicoes);

            /* Estado gravado antes do evento: o consumidor do evento já
             * encontra o bike_state atualizado. */
            if (bike_state_set_inclinada(estavel) != ESP_OK) {
                stat_inc(&s_stats.falhas);
                ESP_LOGE(TAG, "falha ao atualizar o bike_state");
            }
            ESP_LOGI(TAG, "inclinacao %s", estavel ? "PERIGOSA" : "normal");
            enviar_evento(ev);
        }
    }

    xSemaphoreGive(s_sem_fim);
    vTaskDelete(NULL);
}

/* ============================================================================
 *  API
 * ========================================================================== */

/**
 * @brief Valida a configuração, zera as estatísticas e cria a Task Inclinação.
 *
 * Ordem de operações: (1) valida `cfg`, a fila e o período (0 seleciona
 * `INCLINACAO_PERIODO_MS`; mínimo `INCLINACAO_PERIODO_MIN_MS` = 20 ms;
 * múltiplo do tique); (2) sob `s_mux`, recusa se `s_rodando` e, caso
 * contrário, reserva, limpa `s_parar` e zera `s_stats`; (3) copia `cfg` e o
 * período; (4) cria `s_sem_fim` na primeira chamada e o esvazia; (5) cria
 * a task e publica o handle sob `s_mux`.
 *
 * @param cfg Configuração (pertence ao chamador; copiada para `s_cfg`).
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_ARG se `cfg` ou
 *         `fila_eventos` for NULL ou se o período for inválido;
 *         ESP_ERR_INVALID_STATE se a task já estiver em execução.
 *
 * @par Contexto de execução
 * Qualquer task (em produção, `app_main`). Não bloqueia. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): `s_rodando`, `s_parar`, `s_stats`, `s_handle`;
 *   também tomado por `task_inclinacao_stop`, `stat_inc`,
 *   `parar_solicitado`, `task_inclinacao`, `task_inclinacao_stats_obter` e
 *   `task_inclinacao_stack_livre_bytes`.
 * - `s_cfg`, `s_periodo_ms`: escritos sem trava, antes de a task existir.
 * - `s_sem_fim`: criado (uma vez) e esvaziado.
 *
 * @par Efeitos colaterais
 * Cria a task; `ESP_LOGI` com prioridade, período e leituras de
 * confirmação; `ESP_LOGW` em `start` duplicado.
 *
 * @par Chamada por
 * main.c: `app_main` (contexto: task principal). Testes:
 * test_task_inclinacao.c (grupos `[hw]` e `[integ]`).
 */
esp_err_t task_inclinacao_start(const task_inclinacao_cfg_t *cfg) {
    if (cfg == NULL || cfg->fila_eventos == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint32_t periodo = (cfg->periodo_ms == 0U) ? INCLINACAO_PERIODO_MS : cfg->periodo_ms;
    if (periodo < INCLINACAO_PERIODO_MIN_MS || (periodo % portTICK_PERIOD_MS) != 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_mux);
    if (s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "start chamado com a task ja rodando");
        return ESP_ERR_INVALID_STATE;
    }
    s_rodando = true;
    s_parar   = false;
    s_stats   = (task_inclinacao_stats_t){0};
    portEXIT_CRITICAL(&s_mux);

    s_cfg        = *cfg;
    s_periodo_ms = periodo;
    if (s_sem_fim == NULL) {
        s_sem_fim = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    }
    (void)xSemaphoreTake(s_sem_fim, 0);

    const TaskHandle_t h = xTaskCreateStatic(task_inclinacao, "task_inclinacao",
                                             sizeof(s_stack) / sizeof(s_stack[0]),
                                             NULL, PRIO_INCLINACAO, s_stack, &s_tcb);
    portENTER_CRITICAL(&s_mux);
    s_handle = h;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "iniciada (prio %d, periodo %u ms, %d amostras para confirmar)",
             PRIO_INCLINACAO, (unsigned)periodo, CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO);
    return ESP_OK;
}

/**
 * @brief Solicita o término da Task Inclinação e aguarda a confirmação.
 *
 * Ordem de operações: (1) sob `s_mux`, recusa se a task não estiver em
 * execução e marca `s_parar`; (2) aguarda `s_sem_fim` por até
 * 3 x `s_periodo_ms` + 100 ms (700 ms com o período padrão); (3) aguarda
 * 30 ms para a task IDLE liberar o TCB; (4) sob `s_mux`, limpa `s_rodando`
 * e `s_handle`.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se a task não estiver em
 *         execução; ESP_ERR_TIMEOUT se o semáforo não for dado no prazo
 *         (nesse caso `s_rodando` permanece true).
 *
 * @par Contexto de execução
 * Qualquer task. Bloqueante: até o prazo do passo (2) mais 30 ms. Não pode
 * ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): `s_rodando`, `s_parar`, `s_handle`.
 * - `s_sem_fim` (semáforo binário): tomado aqui; dado por
 *   `task_inclinacao`.
 *
 * @par Efeitos colaterais
 * `ESP_LOGE` se a task não terminar no prazo.
 *
 * @par Chamada por
 * Testes: test_fixture.c (`fixture_desmontar_tudo`) e
 * test_task_inclinacao.c. Não é chamada pelo firmware de produção.
 */
esp_err_t task_inclinacao_stop(void) {
    portENTER_CRITICAL(&s_mux);
    if (!s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_STATE;
    }
    s_parar = true;
    portEXIT_CRITICAL(&s_mux);

    const TickType_t prazo = MS_PARA_TICKS_CEIL(3U * s_periodo_ms + 100U);
    if (xSemaphoreTake(s_sem_fim, prazo) != pdTRUE) {
        ESP_LOGE(TAG, "task nao terminou no prazo");
        return ESP_ERR_TIMEOUT;
    }
    vTaskDelay(MS_PARA_TICKS_CEIL(30U));   /* a IDLE libera o TCB antes da reutilização */

    portENTER_CRITICAL(&s_mux);
    s_rodando = false;
    s_handle  = NULL;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

/**
 * @brief Copia as estatísticas da task de forma consistente.
 *
 * @param stats Destino (pertence ao chamador).
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `stats` for NULL.
 *
 * @par Contexto de execução
 * Qualquer task. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): a cópia de `s_stats` ocorre inteira sob a trava.
 *
 * @par Chamada por
 * main.c: `imprimir_diagnostico` (contexto: task principal). Testes:
 * test_task_inclinacao.c.
 */
esp_err_t task_inclinacao_stats_obter(task_inclinacao_stats_t *stats) {
    if (stats == NULL) { return ESP_ERR_INVALID_ARG; }
    portENTER_CRITICAL(&s_mux);
    *stats = s_stats;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

/**
 * @brief Devolve a menor sobra de pilha já observada da task, em bytes.
 *
 * @return Sobra mínima em bytes; 0 se a task não existir.
 *
 * @par Contexto de execução
 * Qualquer task. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a leitura de `s_handle`.
 *
 * @par Chamada por
 * main.c: `imprimir_diagnostico` (contexto: task principal). Testes:
 * test_task_inclinacao.c.
 */
uint32_t task_inclinacao_stack_livre_bytes(void) {
    portENTER_CRITICAL(&s_mux);
    const TaskHandle_t h = s_handle;
    portEXIT_CRITICAL(&s_mux);
    return (h == NULL) ? 0U : (uint32_t)uxTaskGetStackHighWaterMark(h);
}
