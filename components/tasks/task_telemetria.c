/*
 * ============================================================================
 *  task_telemetria.c  -  Formatação da linha e Task Telemetria
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Produz o relatório periódico do sistema: agrega as amostras de
 *    velocidade da Task Roda, combina-as com o estado da bicicleta e entrega
 *    uma linha `TEL chave=valor` ao escritor (console por padrão). Contém
 *    também as funções puras de agregação e de formatação, testáveis sem
 *    hardware. Não comanda nenhum atuador.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Task `task_telemetria` (prioridade `PRIO_TELEMETRIA` = 1, pilha
 *    `STACK_TELEMETRIA_BYTES` = 4096 bytes). Fluxo de cada ciclo (a cada
 *    `TELEMETRIA_PERIODO_MS` = 1000 ms, com `xTaskDelayUntil`):
 *      1. Esvazia a fila de amostras da Roda, sem bloquear.
 *      2. Obtém um snapshot do bike_state; se falhar, não emite a linha.
 *      3. Agrega, formata e entrega a linha ao escritor.
 *    As funções da API executam no contexto da task chamadora.
 *
 *  RECURSOS COMPARTILHADOS
 *  +----------------------+-------------------------+--------------------------------+---------------------------------+--------------------------------+
 *  | Recurso              | Tipo                    | Quem escreve                   | Quem lê                         | Proteção                       |
 *  +----------------------+-------------------------+--------------------------------+---------------------------------+--------------------------------+
 *  | `s_cfg.fila_         | fila (*queue*) de       | Task Roda (`xQueueSend`,       | `task_telemetria`               | primitiva do FreeRTOS          |
 *  | telemetria`          | `amostra_roda_t`        | timeout 0)                     | (`xQueueReceive`, timeout 0)    |                                |
 *  | bike_state           | estado da bicicleta     | demais tasks                   | `task_telemetria` (snapshot)    | exclusão mútua (*mutex*) do    |
 *  |                      |                         |                                |                                 | bike_state, timeout de 20 ms   |
 *  | `s_stats`            | `task_telemetria_       | `stat_add` (task);             | `task_telemetria_stats_obter`   | seção crítica `s_mux`          |
 *  |                      | stats_t`                | `start` (zera)                 |                                 | (`portMUX`)                    |
 *  | `s_rodando`,         | `bool` static           | `task_telemetria_start`,       | `parar_solicitado` (task),      | seção crítica `s_mux`          |
 *  | `s_parar`            |                         | `task_telemetria_stop`         | `start`/`stop`                  |                                |
 *  | `s_handle`           | `TaskHandle_t` static   | `start`/`stop`                 | `task_telemetria_stack_livre_   | seção crítica `s_mux`          |
 *  |                      |                         |                                | bytes`                          |                                |
 *  | `s_cfg`,             | static                  | `task_telemetria_start` (antes | `task_telemetria`; `stop`       | ordem: escritos antes de a     |
 *  | `s_periodo_ms`       |                         | de criar a task)               | (`s_periodo_ms`)                | task existir                   |
 *  | `s_sem_fim`          | semáforo binário        | `task_telemetria` (`give`)     | `task_telemetria_stop` (`take`);| primitiva do FreeRTOS          |
 *  |                      | estático                |                                | `start` (esvazia)               |                                |
 *  | console (UART0)      | periférico              | `escritor_console`; logs de    | -                               | uma única chamada de `printf`  |
 *  |                      |                         | todas as tasks                 |                                 | por linha                      |
 *  +----------------------+-------------------------+--------------------------------+---------------------------------+--------------------------------+
 *    Atuadores: nenhum.
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    - bike_state: `bike_state_snapshot`.
 *    - Fila de telemetria: `amostra_roda_t` (tasks_amostras.h).
 *    - Escritor: `telemetria_escritor_t` (task_telemetria.h).
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - As funções da API não podem ser chamadas de ISR.
 *    - A linha de telemetria não é log: sai pelo escritor, sem prefixo de
 *      nível ou de tempo. O texto da linha é verificado literalmente pelo
 *      teste "formatar: texto EXATO da linha (golden test)".
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bike_state.h"
#include "task_telemetria.h"
#include "tasks_amostras.h"
#include "tasks_config.h"

/* ---------------------------------------------------------------------------
 * Identificador (TAG) do módulo no sistema de log. Constante; somente
 * leitura. Usado também pela fixture de teste em `esp_log_level_set`.
 *
 * Níveis de log (justificativa):
 *   ESP_LOGI : início da task.
 *   ESP_LOGW : linha descartada por exceder o buffer (não deve ocorrer: o
 *              buffer cobre o pior caso calculado) e `start` duplicado.
 *   ESP_LOGE : bike_state indisponível, uma única vez por sequência de
 *              falhas; término fora do prazo.
 *   A própria linha de telemetria não é log: sai pelo escritor, sem
 *   prefixo de nível ou de tempo.
 * ------------------------------------------------------------------------- */
static const char *TAG = "task_telemetria";

/* ---------------------------------------------------------------------------
 * Verificações em tempo de compilação.
 *   - Período múltiplo do tique (exigência de `xTaskDelayUntil`).
 *   - Período mínimo maior que um tique (0 significa "usar o padrão").
 *   - O lote lido por ciclo (`TELEMETRIA_AMOSTRAS_MAX`) comporta a fila
 *     inteira da Roda (`FILA_TELEMETRIA_LEN`).
 * ------------------------------------------------------------------------- */
_Static_assert((TELEMETRIA_PERIODO_MS % portTICK_PERIOD_MS) == 0U, "periodo deve ser multiplo do tick");
_Static_assert(TELEMETRIA_PERIODO_MIN_MS > portTICK_PERIOD_MS, "minimo deve ser maior que 1 tick (0 significa padrao)");
_Static_assert(FILA_TELEMETRIA_LEN <= TELEMETRIA_AMOSTRAS_MAX, "a fila da Roda nao cabe no lote lido por ciclo");

/* ============================================================================
 *  Lógica pura
 * ========================================================================== */

/**
 * @brief Calcula a média ponderada pelo intervalo e o máximo das velocidades das amostras.
 *
 * Para cada amostra válida (finita e não negativa): soma v, v x dt e dt
 * (dt = `intervalo_ms`) e atualiza o máximo. Média = soma(v x dt) /
 * soma(dt); se soma(dt) = 0, média simples soma(v) / n. Uma amostra que
 * cobriu 500 ms pesa mais que uma de 100 ms (por exemplo, após um ciclo
 * atrasado da Roda).
 *
 * @param amostras Vetor de amostras (somente leitura; pertence ao chamador).
 * @param n        Número de amostras no vetor.
 * @return Agregado; todos os campos zero se `amostras` for NULL, `n` = 0 ou
 *         nenhuma amostra for válida.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * task_telemetria.c: `task_telemetria` (contexto: task). Testes:
 * test_task_telemetria.c (grupo `[logica]`).
 */
telemetria_agregado_t telemetria_agregar(const amostra_roda_t *amostras, size_t n) {
    telemetria_agregado_t r = { .n = 0, .vel_media_kmh = 0.0f, .vel_max_kmh = 0.0f };
    if (amostras == NULL || n == 0U) {
        return r;
    }

    float    soma_v = 0.0f, soma_vdt = 0.0f, soma_dt = 0.0f, maximo = 0.0f;
    uint32_t validas = 0;
    for (size_t i = 0; i < n; i++) {
        const float v = amostras[i].velocidade_kmh;
        /* `isfinite` descarta NaN e infinito; a segunda condição, negativos. */
        if (!isfinite(v) || v < 0.0f) {
            continue;
        }
        const float dt = (float)amostras[i].intervalo_ms;
        validas++;
        soma_v   += v;
        soma_vdt += v * dt;
        soma_dt  += dt;
        if (v > maximo) { maximo = v; }
    }
    if (validas == 0U) {
        return r;
    }
    r.n = validas;
    /* Média ponderada pelo tempo: uma amostra que cobriu 500 ms pesa mais que
     * uma de 100 ms (por exemplo, ciclo atrasado). Sem intervalos, média
     * simples. */
    r.vel_media_kmh = (soma_dt > 0.0f) ? (soma_vdt / soma_dt) : (soma_v / (float)validas);
    r.vel_max_kmh   = maximo;
    return r;
}

/**
 * @brief Formata a linha `TEL ...` em `buf`, descartando-a se não couber.
 *
 * Os campos seguem o formato documentado em task_telemetria.h; booleanos
 * saem como 0 ou 1 e valores em ponto flutuante com uma casa decimal.
 * Justificativa de projeto: `snprintf` nunca escreve além de `tamanho` e
 * devolve o comprimento que a linha teria; se esse valor for >= `tamanho`,
 * houve truncamento e a linha é recusada em vez de ser entregue cortada.
 * `sprintf`, sem limite, poderia exceder o buffer.
 *
 * @param buf     Buffer de destino (pertence ao chamador).
 * @param tamanho Capacidade de `buf`, em bytes (inclui o NUL).
 * @param t_ms    Instante, em ms desde a partida.
 * @param e       Estado da bicicleta (somente leitura).
 * @param a       Agregado das amostras (somente leitura).
 * @return Comprimento da linha (sem o NUL); -1 se algum ponteiro for NULL,
 *         se `tamanho` = 0, em erro de formatação ou se a linha não couber.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * task_telemetria.c: `task_telemetria` (contexto: task). Testes:
 * test_task_telemetria.c (grupo `[logica]`, inclusive o teste "golden").
 */
int telemetria_formatar_linha(char *buf, size_t tamanho, int64_t t_ms, const estado_bicicleta_t *e, const telemetria_agregado_t *a) {
    if (buf == NULL || tamanho == 0U || e == NULL || a == NULL) {
        return -1;
    }
    /* `snprintf` nunca escreve além de `tamanho` e devolve o comprimento
     * que a linha teria. Se for >= `tamanho`, houve truncamento: a linha é
     * descartada em vez de enviada cortada. (`sprintf`, sem limite,
     * excederia o buffer.) */
    const int n = snprintf(buf, tamanho,
        "TEL t=%lld vel=%.1f vmed=%.1f vmax=%.1f n=%u pulsos=%u frenagens=%u "
        "freio=%d carreg=%d botao=%d assist=%d duty=%u incl=%d temp=%.1f",
        (long long)t_ms,
        (double)e->velocidade_kmh, (double)a->vel_media_kmh, (double)a->vel_max_kmh,
        (unsigned)a->n, (unsigned)e->pulsos_total, (unsigned)e->contador_frenagens,
        e->freio_acionado ? 1 : 0, e->carregador_ligado ? 1 : 0,
        e->assistencia_solicitada ? 1 : 0, e->assistencia_ativa ? 1 : 0,
        (unsigned)e->motor_duty_pct, e->inclinada ? 1 : 0,
        (double)e->temperatura_c);
    if (n < 0 || (size_t)n >= tamanho) {
        return -1;
    }
    return n;
}

/* ============================================================================
 *  Estado da task (alocação estática, como nas demais tasks)
 * ========================================================================== */

/* ---------------------------------------------------------------------------
 * Alocação estática da task e do semáforo binário de parada (justificativa
 * de projeto em task_freio.c).
 *   `s_tcb`, `s_stack`: bloco de controle e pilha; reutilizados a cada
 *                       `start`, após a limpeza pela task IDLE.
 *   `s_sem_fim`       : criado no primeiro `start` e nunca destruído; dado
 *                       pela task ao sair, tomado por
 *                       `task_telemetria_stop`, esvaziado por `start`.
 * ------------------------------------------------------------------------- */
static StaticTask_t s_tcb;
static StackType_t  s_stack[STACK_TELEMETRIA_BYTES] __attribute__((aligned(portBYTE_ALIGNMENT)));
static StaticSemaphore_t s_sem_buf;
static SemaphoreHandle_t s_sem_fim = NULL;

/* ---------------------------------------------------------------------------
 * Estado de controle compartilhado entre a task e os chamadores da API
 * (mesma justificativa do `portMUX` da Task Freio).
 *   `s_mux`       : protege `s_rodando`, `s_parar`, `s_handle` e `s_stats`.
 *   `s_rodando`   : true entre `start` e o fim de `stop`.
 *   `s_parar`     : pedido de término; lido em `parar_solicitado`.
 *   `s_handle`    : handle da task; lido por
 *                   `task_telemetria_stack_livre_bytes`.
 *   `s_stats`     : contadores; escritos pela task (`stat_add`), zerados
 *                   por `start`, copiados por `task_telemetria_stats_obter`.
 *   `s_cfg`       : cópia da configuração (fila, escritor e contexto);
 *                   escrita por `start` antes de criar a task, depois
 *                   apenas lida.
 *   `s_periodo_ms`: período efetivo, em ms; escrito por `start` antes de
 *                   criar a task; lido pela task e por `stop` (prazo).
 * ------------------------------------------------------------------------- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool                    s_rodando = false;
static bool                    s_parar   = false;
static TaskHandle_t            s_handle  = NULL;
static task_telemetria_stats_t s_stats;
static task_telemetria_cfg_t   s_cfg;
static uint32_t                s_periodo_ms = TELEMETRIA_PERIODO_MS;

/**
 * @brief Soma um valor a um contador de `s_stats` dentro da seção crítica.
 *
 * @param campo Endereço de um campo de `s_stats`.
 * @param v     Valor a somar.
 *
 * @par Contexto de execução
 * Task `task_telemetria`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege `s_stats`, lido por
 *   `task_telemetria_stats_obter` e zerado por `task_telemetria_start`.
 *
 * @par Chamada por
 * task_telemetria.c: `task_telemetria` (contexto: task).
 */
static void stat_add(uint32_t *campo, uint32_t v) {
    portENTER_CRITICAL(&s_mux);
    *campo += v;
    portEXIT_CRITICAL(&s_mux);
}

/**
 * @brief Informa se `task_telemetria_stop` solicitou o término da task.
 *
 * @return true se o término foi solicitado.
 *
 * @par Contexto de execução
 * Task `task_telemetria`, a cada ciclo. Não bloqueia.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a leitura de `s_parar`.
 *
 * @par Chamada por
 * task_telemetria.c: `task_telemetria` (contexto: task).
 */
static bool parar_solicitado(void) {
    portENTER_CRITICAL(&s_mux);
    const bool p = s_parar;
    portEXIT_CRITICAL(&s_mux);
    return p;
}

/**
 * @brief Escritor padrão: imprime a linha na UART do console, seguida de '\n'.
 *
 * Uma única chamada de `printf` por linha, para que a linha não seja
 * intercalada com o log de outra task. Pode bloquear se o buffer de
 * transmissão estiver cheio, o que é aceitável: esta é a task de menor
 * prioridade e o período não acumula atraso (`xTaskDelayUntil`).
 *
 * @param linha   Texto da linha (somente leitura; pertence à task).
 * @param tamanho Comprimento da linha, em bytes.
 * @param ctx     Não utilizado.
 *
 * @par Contexto de execução
 * Task `task_telemetria`. Pode bloquear na UART.
 *
 * @par Recursos compartilhados
 * - console (UART0): compartilhado com o log de todas as tasks; a
 *   atomicidade de cada linha decorre da chamada única de `printf`.
 *
 * @par Chamada por
 * task_telemetria.c: `task_telemetria`, por ponteiro, quando
 * `s_cfg.escritor` é NULL (contexto: task).
 */
static void escritor_console(const char *linha, size_t tamanho, void *ctx) {
    (void)ctx;
    printf("%.*s\n", (int)tamanho, linha);
}

/* ============================================================================
 *  A task
 * ========================================================================== */

/**
 * @brief Corpo da Task Telemetria: emite uma linha por período fixo.
 *
 * Inicialização: período em ticks e escritor efetivo (o configurado ou
 * `escritor_console`). O vetor de amostras (`TELEMETRIA_AMOSTRAS_MAX` = 16)
 * e o buffer da linha (`TELEMETRIA_LINHA_MAX` = 384 bytes) são locais, na
 * pilha da task.
 *
 * A cada ciclo: (1) `xTaskDelayUntil`; (2) verifica o pedido de término;
 * (3) contabiliza o ciclo e o atraso; (4) esvazia a fila da Roda (até 16
 * amostras, sem bloquear) e contabiliza as amostras; (5) obtém o snapshot
 * do bike_state; em falha, conta, registra log apenas na primeira falha da
 * sequência e não emite a linha (as amostras lidas nesse ciclo não são
 * relatadas); (6) agrega, formata com `t_ms` = `esp_timer_get_time()` /
 * 1000 e, se a linha couber, entrega-a ao escritor; caso contrário, conta
 * e registra aviso. Ao sair, dá `s_sem_fim` e exclui a si mesma.
 *
 * @param arg Não utilizado (NULL).
 *
 * @par Contexto de execução
 * Task `task_telemetria`, prioridade `PRIO_TELEMETRIA` (1). Bloqueia em
 * `xTaskDelayUntil`, no mutex do bike_state (até 20 ms) e no escritor.
 *
 * @par Recursos compartilhados
 * - fila `s_cfg.fila_telemetria`: produtor Task Roda; consumidor esta
 *   task.
 * - mutex do bike_state: tomado em `bike_state_snapshot`; nenhum outro
 *   mutex é mantido ao mesmo tempo.
 * - console (via `escritor_console`) ou escritor injetado.
 * - `s_stats` via `stat_add`; `s_parar`; `s_sem_fim`.
 *
 * @par Efeitos colaterais
 * Escrita da linha; `ESP_LOGE` na primeira falha de snapshot de uma
 * sequência; `ESP_LOGW` em linha descartada.
 *
 * @par Chamada por
 * Kernel do FreeRTOS, a partir de `xTaskCreateStatic` em
 * `task_telemetria_start`.
 */
static void task_telemetria(void *arg) {
    (void)arg;
    const TickType_t periodo_ticks = pdMS_TO_TICKS(s_periodo_ms);
    const telemetria_escritor_t escrever = (s_cfg.escritor != NULL) ? s_cfg.escritor : escritor_console;

    amostra_roda_t amostras[TELEMETRIA_AMOSTRAS_MAX];
    char           linha[TELEMETRIA_LINHA_MAX];
    bool           em_falha = false;
    TickType_t     acordar = xTaskGetTickCount();

    for (;;) {
        /* Período fixo: a escrita na UART é lenta e variável. Com
         * `vTaskDelay`, a duração de cada escrita se somaria ao período
         * (deriva); com `xTaskDelayUntil`, o relatório sai a cada 1 s
         * exato. */
        const BaseType_t esperou = xTaskDelayUntil(&acordar, periodo_ticks);
        if (parar_solicitado()) {
            break;
        }
        stat_add(&s_stats.ciclos, 1U);
        if (esperou != pdTRUE) { stat_add(&s_stats.ciclos_atrasados, 1U); }

        /* 1) Esvazia as amostras da Roda, sem bloquear. */
        size_t n = 0;
        while (n < TELEMETRIA_AMOSTRAS_MAX &&
               xQueueReceive(s_cfg.fila_telemetria, &amostras[n], 0) == pdTRUE) {
            n++;
        }
        stat_add(&s_stats.amostras_consumidas, (uint32_t)n);

        /* 2) Estado. Sem ele não há o que relatar: não emite e conta. */
        estado_bicicleta_t estado;
        if (bike_state_snapshot(&estado) != ESP_OK) {
            stat_add(&s_stats.falhas, 1U);
            if (!em_falha) {
                ESP_LOGE(TAG, "bike_state indisponivel: nenhuma linha sera emitida");
                em_falha = true;
            }
            continue;
        }
        em_falha = false;

        /* 3) Agrega, formata e entrega. */
        const telemetria_agregado_t agg = telemetria_agregar(amostras, n);
        const int64_t t_ms = esp_timer_get_time() / 1000;
        const int len = telemetria_formatar_linha(linha, sizeof(linha), t_ms, &estado, &agg);
        if (len < 0) {
            stat_add(&s_stats.linhas_descartadas, 1U);
            ESP_LOGW(TAG, "linha nao coube no buffer: descartada");
            continue;
        }
        escrever(linha, (size_t)len, s_cfg.escritor_ctx);
        stat_add(&s_stats.linhas_enviadas, 1U);
    }

    xSemaphoreGive(s_sem_fim);
    vTaskDelete(NULL);
}

/* ============================================================================
 *  API
 * ========================================================================== */

/**
 * @brief Valida a configuração, zera as estatísticas e cria a Task Telemetria.
 *
 * Ordem de operações: (1) valida `cfg`, a fila e o período (0 seleciona
 * `TELEMETRIA_PERIODO_MS`; mínimo `TELEMETRIA_PERIODO_MIN_MS` = 50 ms;
 * múltiplo do tique); (2) sob `s_mux`, recusa se `s_rodando` e, caso
 * contrário, reserva, limpa `s_parar` e zera `s_stats`; (3) copia `cfg` e
 * o período; (4) cria `s_sem_fim` na primeira chamada e o esvazia;
 * (5) cria a task e publica o handle sob `s_mux`.
 *
 * @param cfg Configuração (pertence ao chamador; copiada para `s_cfg`).
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_ARG se `cfg` ou
 *         `fila_telemetria` for NULL ou se o período for inválido;
 *         ESP_ERR_INVALID_STATE se a task já estiver em execução.
 *
 * @par Contexto de execução
 * Qualquer task (em produção, `app_main`). Não bloqueia. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): `s_rodando`, `s_parar`, `s_stats`, `s_handle`;
 *   também tomado por `task_telemetria_stop`, `stat_add`,
 *   `parar_solicitado`, `task_telemetria_stats_obter` e
 *   `task_telemetria_stack_livre_bytes`.
 * - `s_cfg`, `s_periodo_ms`: escritos sem trava, antes de a task existir.
 * - `s_sem_fim`: criado (uma vez) e esvaziado.
 *
 * @par Efeitos colaterais
 * Cria a task; `ESP_LOGI` com prioridade e período; `ESP_LOGW` em `start`
 * duplicado.
 *
 * @par Chamada por
 * main.c: `app_main` (contexto: task principal). Testes:
 * test_task_telemetria.c (grupos `[hw]` e `[integ]`).
 */
esp_err_t task_telemetria_start(const task_telemetria_cfg_t *cfg) {
    if (cfg == NULL || cfg->fila_telemetria == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint32_t periodo = (cfg->periodo_ms == 0U) ? TELEMETRIA_PERIODO_MS : cfg->periodo_ms;
    if (periodo < TELEMETRIA_PERIODO_MIN_MS || (periodo % portTICK_PERIOD_MS) != 0U) {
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
    s_stats   = (task_telemetria_stats_t){0};
    portEXIT_CRITICAL(&s_mux);

    s_cfg        = *cfg;
    s_periodo_ms = periodo;
    if (s_sem_fim == NULL) {
        s_sem_fim = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    }
    (void)xSemaphoreTake(s_sem_fim, 0);

    const TaskHandle_t h = xTaskCreateStatic(task_telemetria, "task_telemetria",
                                             sizeof(s_stack) / sizeof(s_stack[0]),
                                             NULL, PRIO_TELEMETRIA, s_stack, &s_tcb);
    portENTER_CRITICAL(&s_mux);
    s_handle = h;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "iniciada (prio %d, periodo %u ms)", PRIO_TELEMETRIA, (unsigned)periodo);
    return ESP_OK;
}

/**
 * @brief Solicita o término da Task Telemetria e aguarda a confirmação.
 *
 * Ordem de operações: (1) sob `s_mux`, recusa se a task não estiver em
 * execução e marca `s_parar`; (2) aguarda `s_sem_fim` por até
 * 3 x `s_periodo_ms` + 300 ms (3300 ms com o período padrão); (3) aguarda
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
 *   `task_telemetria`.
 *
 * @par Efeitos colaterais
 * `ESP_LOGE` se a task não terminar no prazo.
 *
 * @par Chamada por
 * Testes: test_fixture.c (`fixture_desmontar_tudo`) e
 * test_task_telemetria.c. Não é chamada pelo firmware de produção.
 */
esp_err_t task_telemetria_stop(void) {
    portENTER_CRITICAL(&s_mux);
    if (!s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_STATE;
    }
    s_parar = true;
    portEXIT_CRITICAL(&s_mux);

    const TickType_t prazo = MS_PARA_TICKS_CEIL(3U * s_periodo_ms + 300U);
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
 * test_task_telemetria.c.
 */
esp_err_t task_telemetria_stats_obter(task_telemetria_stats_t *stats) {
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
 * test_task_telemetria.c.
 */
uint32_t task_telemetria_stack_livre_bytes(void) {
    portENTER_CRITICAL(&s_mux);
    const TaskHandle_t h = s_handle;
    portEXIT_CRITICAL(&s_mux);
    return (h == NULL) ? 0U : (uint32_t)uxTaskGetStackHighWaterMark(h);
}
