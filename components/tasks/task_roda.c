/*
 * ============================================================================
 *  task_roda.c  -  Implementação da Task Roda
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Mede a velocidade da bicicleta a partir dos pulsos do sensor Hall,
 *    publica velocidade e odômetro no bike_state e alimenta a telemetria.
 *    Contém também as funções puras do cálculo (velocidade, janela móvel,
 *    plausibilidade, validade do intervalo), testáveis sem hardware. Não
 *    comanda nenhum atuador.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Task `task_roda` (prioridade `PRIO_RODA` = 3, pilha `STACK_RODA_BYTES`
 *    = 3072 bytes). Fluxo de cada ciclo:
 *      1. `xTaskDelayUntil`: dorme até o próximo instante do período fixo.
 *      2. Mede o intervalo real desde a última coleta (`esp_timer`).
 *      3. Coleta os pulsos do Hall (leitura e zeramento atômicos), calcula
 *         a velocidade da coleta, descarta-a se implausível e alimenta a
 *         janela móvel.
 *      4. Grava no bike_state e envia a amostra à telemetria sem bloquear.
 *    As funções da API executam no contexto da task chamadora.
 *
 *  RECURSOS COMPARTILHADOS
 *  +----------------------+-----------------------+--------------------------------+---------------------------------+--------------------------------+
 *  | Recurso              | Tipo                  | Quem escreve                   | Quem lê                         | Proteção                       |
 *  +----------------------+-----------------------+--------------------------------+---------------------------------+--------------------------------+
 *  | contador do Hall     | `uint32_t` static     | ISR `isr_hall` (incrementa)    | `task_roda` via                 | seção crítica `portMUX` do     |
 *  | (`s_hall_pulsos`,    |                       |                                | `sensors_hall_pulsos_coletar`   | sensors_irq                    |
 *  | sensors_irq.c)       |                       |                                | (lê e zera)                     |                                |
 *  | `s_cfg.fila_         | fila (*queue*) de     | `task_roda` (`xQueueSend`,     | Task Telemetria                 | primitiva do FreeRTOS          |
 *  | telemetria`          | `amostra_roda_t`      | timeout 0)                     |                                 |                                |
 *  | bike_state           | estado da bicicleta   | `task_roda` (velocidade,       | demais tasks                    | exclusão mútua (*mutex*) do    |
 *  |                      |                       | pulsos); demais tasks          |                                 | bike_state, timeout de 20 ms   |
 *  | `s_stats`            | `task_roda_stats_t`   | `stat_inc`, `registrar_ciclo`  | `task_roda_stats_obter`         | seção crítica `s_mux`          |
 *  |                      |                       | (task); `task_roda_start`      |                                 | (`portMUX`)                    |
 *  | `s_rodando`,         | `bool` static         | `task_roda_start`,             | `parar_solicitado` (task),      | seção crítica `s_mux`          |
 *  | `s_parar`            |                       | `task_roda_stop`               | `task_roda_start`/`_stop`       |                                |
 *  | `s_handle`           | `TaskHandle_t` static | `task_roda_start`/`_stop`      | `task_roda_stack_livre_bytes`   | seção crítica `s_mux`          |
 *  | `s_cfg`,             | static                | `task_roda_start` (antes de    | `task_roda`; `task_roda_stop`   | ordem: escritos antes de a     |
 *  | `s_periodo_ms`       |                       | criar a task)                  | (`s_periodo_ms`)                | task existir                   |
 *  | `s_sem_fim`          | semáforo binário      | `task_roda` (`give` ao sair)   | `task_roda_stop` (`take`);      | primitiva do FreeRTOS          |
 *  |                      | estático              |                                | `task_roda_start` (esvazia)     |                                |
 *  +----------------------+-----------------------+--------------------------------+---------------------------------+--------------------------------+
 *    Atuadores: nenhum.
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    - sensors_irq: `sensors_hall_pulsos_coletar`.
 *    - bike_state : `bike_state_set_velocidade`.
 *    - Fila de telemetria: `amostra_roda_t` (tasks_amostras.h).
 *    - Kconfig: `CONFIG_BIKE_RODA_CIRCUNFERENCIA_MM`,
 *      `CONFIG_BIKE_RODA_PULSOS_POR_VOLTA`, `CONFIG_BIKE_RODA_JANELA_AMOSTRAS`.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - As funções da API não podem ser chamadas de ISR.
 *    - A task nunca bloqueia no envio à fila de telemetria (timeout 0).
 *    - As funções puras não acessam estado global e são reentrantes.
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bike_state.h"
#include "sensors_irq.h"
#include "task_roda.h"
#include "tasks_amostras.h"
#include "tasks_config.h"

/* ---------------------------------------------------------------------------
 * Identificador (TAG) do módulo no sistema de log. Constante; somente
 * leitura. Usado também pela fixture de teste em `esp_log_level_set`.
 *
 * Níveis de log (justificativa):
 *   ESP_LOGI : início da task (evento único).
 *   ESP_LOGW : amostra descartada por implausível (indica ruído real no
 *              sinal do Hall) e `start` duplicado.
 *   ESP_LOGE : falha de sensor ou do bike_state e término fora do prazo.
 *   A amostra de telemetria descartada por fila cheia não registra log
 *   (pode ocorrer a cada ciclo se a telemetria estiver atrasada); apenas o
 *   contador é incrementado. Nenhum log é emitido em um ciclo normal.
 * ------------------------------------------------------------------------- */
static const char *TAG = "task_roda";

/* ---------------------------------------------------------------------------
 * Verificações em tempo de compilação.
 *   - `xTaskDelayUntil` exige período múltiplo do tique; caso contrário o
 *     arredondamento acumula erro. A compilação falha se `RODA_PERIODO_MS`
 *     for alterado para um valor incompatível com o tique configurado.
 *   - A janela configurada no menuconfig não pode exceder `RODA_JANELA_MAX`.
 * ------------------------------------------------------------------------- */
_Static_assert((RODA_PERIODO_MS % portTICK_PERIOD_MS) == 0U,
               "RODA_PERIODO_MS deve ser multiplo do periodo do tick");
_Static_assert(CONFIG_BIKE_RODA_JANELA_AMOSTRAS <= RODA_JANELA_MAX,
               "janela configurada maior que RODA_JANELA_MAX");

/* ---------------------------------------------------------------------------
 * Alocação estática da task e do semáforo binário de parada (justificativa
 * de projeto em task_freio.c).
 *   `s_tcb`, `s_stack`: bloco de controle e pilha; reutilizados a cada
 *                       `task_roda_start`, após a limpeza pela task IDLE.
 *   `s_sem_fim`       : criado no primeiro `start` e nunca destruído; dado
 *                       por `task_roda` ao sair, tomado por `task_roda_stop`
 *                       e esvaziado por `task_roda_start`.
 * ------------------------------------------------------------------------- */
static StaticTask_t s_tcb;
static StackType_t  s_stack[STACK_RODA_BYTES] __attribute__((aligned(portBYTE_ALIGNMENT)));
static StaticSemaphore_t s_sem_buf;
static SemaphoreHandle_t s_sem_fim = NULL;

/* ---------------------------------------------------------------------------
 * Estado de controle compartilhado entre a task e os chamadores da API
 * (mesma justificativa do `portMUX` da Task Freio).
 *   `s_mux`       : protege `s_rodando`, `s_parar`, `s_handle` e `s_stats`.
 *   `s_rodando`   : true entre `task_roda_start` e o fim de `task_roda_stop`.
 *   `s_parar`     : pedido de término; lido pela task em `parar_solicitado`.
 *   `s_handle`    : handle da task; lido por `task_roda_stack_livre_bytes`.
 *   `s_stats`     : contadores e tempos; escritos pela task, zerados por
 *                   `start`, copiados por `task_roda_stats_obter`.
 *   `s_cfg`       : cópia da configuração; escrita por `start` antes de
 *                   criar a task, depois apenas lida pela task.
 *   `s_periodo_ms`: período efetivo, em ms; escrito por `start` antes de
 *                   criar a task; lido pela task (início) e por
 *                   `task_roda_stop` (prazo). Sem trava: escritor único,
 *                   antes de qualquer leitor concorrente.
 * ------------------------------------------------------------------------- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool              s_rodando = false;
static bool              s_parar   = false;
static TaskHandle_t      s_handle  = NULL;
static task_roda_stats_t s_stats;
static task_roda_cfg_t   s_cfg;
static uint32_t          s_periodo_ms = RODA_PERIODO_MS;

/* ============================================================================
 *  Lógica pura
 * ========================================================================== */

/**
 * @brief Converte pulsos em um intervalo na velocidade correspondente, em km/h.
 *
 * voltas = pulsos / pulsos_por_volta; km/h = voltas x circ_mm /
 * intervalo_ms x 3,6 (mm/ms equivale a m/s). As condições de parâmetro
 * inválido usam a forma negada (`!(x > 0)`), que também rejeita NaN.
 *
 * @param pulsos           Pulsos contados no intervalo.
 * @param intervalo_ms     Duração do intervalo, em ms.
 * @param circ_mm          Circunferência da roda, em mm (> 0).
 * @param pulsos_por_volta Pulsos por volta (> 0).
 * @return Velocidade em km/h; NaN se `intervalo_ms` = 0 ou se `circ_mm` ou
 *         `pulsos_por_volta` não forem positivos.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * task_roda.c: `task_roda` (contexto: task), `roda_janela_velocidade_kmh`.
 * Testes: test_task_roda.c (grupo `[logica]`).
 */
float roda_velocidade_kmh(uint32_t pulsos, uint32_t intervalo_ms, float circ_mm, float pulsos_por_volta) {
    if (intervalo_ms == 0U || !(circ_mm > 0.0f) || !(pulsos_por_volta > 0.0f)) {
        return NAN;
    }
    const float voltas = (float)pulsos / pulsos_por_volta;
    return voltas * circ_mm / (float)intervalo_ms * 3.6f;
}

/**
 * @brief Zera a janela e define a capacidade, limitada a 1..`RODA_JANELA_MAX`.
 *
 * @param j       Janela (pertence ao chamador); NULL é ignorado.
 * @param tamanho Capacidade desejada, em coletas; 0 vira 1, valores acima
 *                de `RODA_JANELA_MAX` (16) viram 16.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum (apenas `*j`).
 *
 * @par Chamada por
 * task_roda.c: `task_roda` (contexto: task). Testes: test_task_roda.c
 * (grupo `[logica]`).
 */
void roda_janela_init(roda_janela_t *j, uint8_t tamanho) {
    if (j == NULL) { return; }
    memset(j, 0, sizeof(*j));
    if (tamanho < 1U) { tamanho = 1U; }
    if (tamanho > RODA_JANELA_MAX) { tamanho = (uint8_t)RODA_JANELA_MAX; }
    j->tamanho = tamanho;
}

/**
 * @brief Acrescenta uma coleta à janela circular, sobrescrevendo a mais antiga quando cheia.
 *
 * Coletas com intervalo 0 são ignoradas: não têm significado físico e
 * anulariam o divisor. Janela não inicializada (`tamanho` = 0) também é
 * ignorada.
 *
 * @param j            Janela (pertence ao chamador); NULL é ignorado.
 * @param pulsos       Pulsos da coleta.
 * @param intervalo_ms Intervalo da coleta, em ms.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum (apenas `*j`).
 *
 * @par Chamada por
 * task_roda.c: `task_roda` (contexto: task). Testes: test_task_roda.c
 * (grupo `[logica]`).
 */
void roda_janela_adicionar(roda_janela_t *j, uint32_t pulsos, uint32_t intervalo_ms) {
    /* Intervalo 0 não tem significado físico (e anularia o divisor). */
    if (j == NULL || j->tamanho == 0U || intervalo_ms == 0U) { return; }
    j->pulsos[j->proximo]       = pulsos;
    j->intervalo_ms[j->proximo] = intervalo_ms;
    j->proximo = (uint8_t)((j->proximo + 1U) % j->tamanho);   /* buffer circular */
    if (j->preenchidas < j->tamanho) { j->preenchidas++; }
}

/**
 * @brief Calcula a velocidade da janela: soma dos pulsos sobre a soma dos intervalos.
 *
 * As posições 0..`preenchidas`-1 contêm dados tanto com o buffer parcial
 * quanto cheio (cheio: `preenchidas` = `tamanho`). A divisão das somas
 * equivale a uma média ponderada pelo tempo de cada coleta.
 *
 * @param j                Janela (somente leitura).
 * @param circ_mm          Circunferência da roda, em mm.
 * @param pulsos_por_volta Pulsos por volta.
 * @return Velocidade em km/h; 0 com a janela vazia (sem dados equivale a
 *         parado); NaN se `j` for NULL ou se os parâmetros forem inválidos.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * task_roda.c: `task_roda` (contexto: task). Testes: test_task_roda.c
 * (grupo `[logica]`).
 */
float roda_janela_velocidade_kmh(const roda_janela_t *j, float circ_mm, float pulsos_por_volta) {
    if (j == NULL) { return NAN; }
    /* As posições 0..preenchidas-1 têm dado, tanto com o buffer parcial
     * quanto cheio (cheio: preenchidas == tamanho). */
    uint32_t soma_pulsos = 0;
    uint32_t soma_ms     = 0;
    for (uint8_t i = 0; i < j->preenchidas; i++) {
        soma_pulsos += j->pulsos[i];
        soma_ms     += j->intervalo_ms[i];
    }
    if (soma_ms == 0U) {
        return 0.0f;     /* sem dados = parado */
    }
    return roda_velocidade_kmh(soma_pulsos, soma_ms, circ_mm, pulsos_por_volta);
}

/**
 * @brief Informa se a velocidade está em 0..`VELOCIDADE_MAX_PLAUSIVEL_KMH` (80 km/h).
 *
 * @param kmh Velocidade, em km/h.
 * @return true se plausível; false acima do máximo, negativa ou NaN.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * task_roda.c: `task_roda` (contexto: task), duas vezes por ciclo (coleta
 * e janela). Testes: test_task_roda.c (grupo `[logica]`).
 */
bool roda_velocidade_plausivel(float kmh) {
    /* Forma afirmativa: com NaN as duas comparações são falsas, logo false. */
    return (kmh >= 0.0f) && (kmh <= VELOCIDADE_MAX_PLAUSIVEL_KMH);
}

/**
 * @brief Informa se o intervalo real atinge `RODA_INTERVALO_MIN_PCT` (50 %) do período.
 *
 * mínimo_us = periodo_ms x 1000 x 50 / 100, em aritmética inteira de 64
 * bits.
 *
 * @param intervalo_us Intervalo real desde a última coleta, em us.
 * @param periodo_ms   Período nominal, em ms.
 * @return true se `intervalo_us` >= mínimo.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * task_roda.c: `task_roda` (contexto: task). Testes: test_task_roda.c
 * (grupo `[logica]`).
 */
bool roda_intervalo_valido(int64_t intervalo_us, uint32_t periodo_ms) {
    const int64_t minimo_us = ((int64_t)periodo_ms * 1000 * RODA_INTERVALO_MIN_PCT) / 100;
    return intervalo_us >= minimo_us;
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
 * Task `task_roda`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege `s_stats`, lido por
 *   `task_roda_stats_obter` e zerado por `task_roda_start`.
 *
 * @par Chamada por
 * task_roda.c: `task_roda` (contexto: task).
 */
static void stat_inc(uint32_t *campo) {
    portENTER_CRITICAL(&s_mux);
    (*campo)++;
    portEXIT_CRITICAL(&s_mux);
}

/**
 * @brief Informa se `task_roda_stop` solicitou o término da task.
 *
 * @return true se o término foi solicitado.
 *
 * @par Contexto de execução
 * Task `task_roda`, a cada ciclo. Não bloqueia.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a leitura de `s_parar`, escrito por
 *   `task_roda_start` e `task_roda_stop`.
 *
 * @par Chamada por
 * task_roda.c: `task_roda` (contexto: task).
 */
static bool parar_solicitado(void) {
    portENTER_CRITICAL(&s_mux);
    const bool p = s_parar;
    portEXIT_CRITICAL(&s_mux);
    return p;
}

/**
 * @brief Registra o início de um ciclo: contagem, atraso, tempos e desvio máximo do período.
 *
 * O desvio é |(t_us - anterior_us) - periodo_us|, calculado somente a
 * partir do segundo ciclo (`anterior_us` >= 0); `desvio_max_us` guarda o
 * maior valor observado.
 *
 * @param t_us        Início deste ciclo, em us.
 * @param anterior_us Início do ciclo anterior, em us; -1 no primeiro ciclo.
 * @param periodo_us  Período nominal, em us.
 * @param atrasado    true se `xTaskDelayUntil` não precisou esperar.
 *
 * @par Contexto de execução
 * Task `task_roda`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): todas as atualizações de `s_stats` ocorrem em uma
 *   única seção crítica, para que `task_roda_stats_obter` leia valores
 *   coerentes entre si.
 *
 * @par Chamada por
 * task_roda.c: `task_roda` (contexto: task).
 */
static void registrar_ciclo(int64_t t_us, int64_t anterior_us, int64_t periodo_us, bool atrasado) {
    portENTER_CRITICAL(&s_mux);
    s_stats.ciclos++;
    if (s_stats.ciclos == 1U) { s_stats.t_primeiro_us = t_us; }
    s_stats.t_ultimo_us = t_us;
    if (atrasado) { s_stats.ciclos_atrasados++; }
    if (anterior_us >= 0) {
        int64_t d = (t_us - anterior_us) - periodo_us;
        if (d < 0) { d = -d; }
        if ((uint32_t)d > s_stats.desvio_max_us) { s_stats.desvio_max_us = (uint32_t)d; }
    }
    portEXIT_CRITICAL(&s_mux);
}

/* ============================================================================
 *  A task
 * ========================================================================== */

/**
 * @brief Corpo da Task Roda: mede a velocidade em período fixo e a publica.
 *
 * Inicialização: lê o período efetivo (`s_periodo_ms`), a circunferência e
 * os pulsos por volta do Kconfig, inicializa a janela com
 * `CONFIG_BIKE_RODA_JANELA_AMOSTRAS` coletas e registra o instante da
 * "última coleta" como o início da task.
 *
 * A cada ciclo: (1) `xTaskDelayUntil`; (2) verifica o pedido de término;
 * (3) `registrar_ciclo`; (4) chama o gancho de teste, se houver; (5) se o
 * intervalo real for menor que 50 % do período, pula o ciclo (os pulsos
 * permanecem no contador do sensor); (6) coleta os pulsos; em falha, conta
 * e pula o ciclo; (7) calcula a velocidade da coleta; se implausível,
 * descarta a coleta inteira (pulsos incluídos) e registra aviso; caso
 * contrário, soma ao odômetro e à janela; (8) calcula a velocidade da
 * janela e, se plausível, atualiza `v_valida` (último valor plausível);
 * (9) grava velocidade e odômetro no bike_state; (10) envia a amostra à
 * telemetria sem bloquear. Ao sair, dá `s_sem_fim` e exclui a si mesma.
 *
 * @param arg Não utilizado (NULL).
 *
 * @par Contexto de execução
 * Task `task_roda`, prioridade `PRIO_RODA` (3). Bloqueia em
 * `xTaskDelayUntil` e no mutex do bike_state (até 20 ms).
 *
 * @par Recursos compartilhados
 * - contador do Hall: coletado via `sensors_hall_pulsos_coletar`
 *   (`portMUX` do sensors_irq; incrementado pela ISR `isr_hall`).
 * - mutex do bike_state: tomado em `bike_state_set_velocidade`; nenhum
 *   outro mutex é mantido ao mesmo tempo.
 * - fila `s_cfg.fila_telemetria`: produtor esta task; consumidor Task
 *   Telemetria.
 * - `s_stats`, `s_parar` (`s_mux`); `s_sem_fim`.
 *
 * @par Efeitos colaterais
 * `ESP_LOGW` em coleta implausível; `ESP_LOGE` em falha do sensor ou do
 * bike_state.
 *
 * @par Chamada por
 * Kernel do FreeRTOS, a partir de `xTaskCreateStatic` em `task_roda_start`.
 */
static void task_roda(void *arg) {
    (void)arg;
    const uint32_t periodo_ms    = s_periodo_ms;
    const TickType_t periodo_ticks = pdMS_TO_TICKS(periodo_ms);
    const int64_t  periodo_us    = (int64_t)periodo_ms * 1000;
    const float    circ          = (float)CONFIG_BIKE_RODA_CIRCUNFERENCIA_MM;
    const float    ppv           = (float)CONFIG_BIKE_RODA_PULSOS_POR_VOLTA;

    roda_janela_t janela;
    roda_janela_init(&janela, CONFIG_BIKE_RODA_JANELA_AMOSTRAS);
    uint32_t pulsos_total   = 0;
    float    v_valida       = 0.0f;
    int64_t  t_coleta_us    = esp_timer_get_time();
    int64_t  t_ciclo_ant_us = -1;

    /* Referência do próximo despertar (`xLastWakeTime`). Inicializada uma
     * única vez com o tique atual; a partir daí, somente `xTaskDelayUntil`
     * a modifica. */
    TickType_t acordar = xTaskGetTickCount();

    for (;;) {
        /* Justificativa de projeto: `xTaskDelayUntil` em vez de `vTaskDelay`.
         *   vTaskDelay(P)      espera P ticks a partir do instante atual. Se
         *                      o trabalho do ciclo leva T, o período real é
         *                      P + T e o erro se acumula: após 100 ciclos,
         *                      100 x T de atraso. A medição prevista a cada
         *                      500 ms ocorreria a cada 530 ms, e o odômetro
         *                      seria distorcido.
         *   xTaskDelayUntil    espera até um instante absoluto (anterior + P).
         *                      O trabalho do ciclo é descontado da espera; o
         *                      período permanece fixo, sem erro acumulado.
         * Retorno: pdTRUE = a task esperou; pdFALSE = o instante já havia
         * passado (ciclo atrasado), e a task prossegue sem dormir para se
         * recuperar. */
        const BaseType_t esperou = xTaskDelayUntil(&acordar, periodo_ticks);
        const int64_t t_ciclo_us = esp_timer_get_time();

        if (parar_solicitado()) {
            break;
        }
        registrar_ciclo(t_ciclo_us, t_ciclo_ant_us, periodo_us, esperou != pdTRUE);
        t_ciclo_ant_us = t_ciclo_us;

        if (s_cfg.gancho_ciclo != NULL) {
            s_cfg.gancho_ciclo();          /* somente testes */
        }

        /* Intervalo real desde a última coleta (não os 500 ms nominais). */
        const int64_t agora_us     = esp_timer_get_time();
        const int64_t intervalo_us = agora_us - t_coleta_us;
        if (!roda_intervalo_valido(intervalo_us, periodo_ms)) {
            continue;   /* cedo demais: os pulsos permanecem no contador do sensor */
        }

        uint32_t pulsos = 0;
        if (sensors_hall_pulsos_coletar(&pulsos) != ESP_OK) {
            stat_inc(&s_stats.falhas);
            ESP_LOGE(TAG, "falha ao coletar os pulsos do Hall");
            continue;
        }
        t_coleta_us = agora_us;

        const uint32_t intervalo_ms = (uint32_t)((intervalo_us + 500) / 1000);   /* arredonda */
        const float v_amostra = roda_velocidade_kmh(pulsos, intervalo_ms, circ, ppv);
        if (!roda_velocidade_plausivel(v_amostra)) {
            /* Defeito: descarta a coleta inteira (pulsos incluídos). */
            stat_inc(&s_stats.leituras_implausiveis);
            ESP_LOGW(TAG, "amostra descartada: %u pulsos em %u ms", (unsigned)pulsos, (unsigned)intervalo_ms);
        } else {
            pulsos_total += pulsos;
            roda_janela_adicionar(&janela, pulsos, intervalo_ms);
        }

        const float v = roda_janela_velocidade_kmh(&janela, circ, ppv);
        if (roda_velocidade_plausivel(v)) {
            v_valida = v;
        }

        if (bike_state_set_velocidade(v_valida, pulsos_total) != ESP_OK) {
            stat_inc(&s_stats.falhas);
            ESP_LOGE(TAG, "falha ao atualizar o bike_state");
        }

        /* Telemetria sem bloquear (timeout 0). Se esta task aguardasse espaço
         * na fila da Telemetria (prioridade 1), a medição de velocidade
         * ficaria retida pela task menos prioritária do sistema. */
        const amostra_roda_t a = {
            .t_us = agora_us, .velocidade_kmh = v_valida,
            .pulsos_total = pulsos_total, .intervalo_ms = intervalo_ms,
        };
        if (xQueueSend(s_cfg.fila_telemetria, &a, 0) != pdTRUE) {
            stat_inc(&s_stats.amostras_descartadas);
        }
    }

    xSemaphoreGive(s_sem_fim);
    vTaskDelete(NULL);
}

/* ============================================================================
 *  API
 * ========================================================================== */

/**
 * @brief Valida a configuração, zera as estatísticas e cria a Task Roda.
 *
 * Ordem de operações: (1) valida `cfg`, a fila e o período (0 seleciona
 * `RODA_PERIODO_MS`; mínimo `RODA_PERIODO_MIN_MS` = 50 ms; múltiplo do
 * tique); (2) sob `s_mux`, recusa se `s_rodando` e, caso contrário,
 * reserva, limpa `s_parar` e zera `s_stats`; (3) copia `cfg` e o período;
 * (4) cria `s_sem_fim` na primeira chamada e o esvazia; (5) cria a task e
 * publica o handle sob `s_mux`.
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
 *   também tomado por `task_roda_stop`, `stat_inc`, `parar_solicitado`,
 *   `registrar_ciclo`, `task_roda_stats_obter` e
 *   `task_roda_stack_livre_bytes`.
 * - `s_cfg`, `s_periodo_ms`: escritos sem trava, antes de a task existir.
 * - `s_sem_fim`: criado (uma vez) e esvaziado.
 *
 * @par Efeitos colaterais
 * Cria a task; `ESP_LOGI` com prioridade, período, janela e
 * circunferência; `ESP_LOGW` em `start` duplicado.
 *
 * @par Chamada por
 * main.c: `app_main` (contexto: task principal). Testes: test_task_roda.c
 * (grupos `[hw]` e `[integ]`).
 */
esp_err_t task_roda_start(const task_roda_cfg_t *cfg) {
    if (cfg == NULL || cfg->fila_telemetria == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint32_t periodo = (cfg->periodo_ms == 0U) ? RODA_PERIODO_MS : cfg->periodo_ms;
    if (periodo < RODA_PERIODO_MIN_MS || (periodo % portTICK_PERIOD_MS) != 0U) {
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
    s_stats   = (task_roda_stats_t){0};
    portEXIT_CRITICAL(&s_mux);

    s_cfg        = *cfg;
    s_periodo_ms = periodo;
    if (s_sem_fim == NULL) {
        s_sem_fim = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    }
    (void)xSemaphoreTake(s_sem_fim, 0);

    const TaskHandle_t h = xTaskCreateStatic(task_roda, "task_roda",
                                             sizeof(s_stack) / sizeof(s_stack[0]),
                                             NULL, PRIO_RODA, s_stack, &s_tcb);
    portENTER_CRITICAL(&s_mux);
    s_handle = h;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "iniciada (prio %d, periodo %u ms, janela %d amostras, roda %d mm)",
             PRIO_RODA, (unsigned)periodo, CONFIG_BIKE_RODA_JANELA_AMOSTRAS,
             CONFIG_BIKE_RODA_CIRCUNFERENCIA_MM);
    return ESP_OK;
}

/**
 * @brief Solicita o término da Task Roda e aguarda a confirmação.
 *
 * Ordem de operações: (1) sob `s_mux`, recusa se a task não estiver em
 * execução e marca `s_parar`; (2) aguarda `s_sem_fim` por até
 * 3 x `s_periodo_ms` + 200 ms (1700 ms com o período padrão): a task só
 * percebe o pedido ao despertar (até um período) e o gancho de teste pode
 * alongar o ciclo; (3) aguarda 30 ms para a task IDLE liberar o TCB;
 * (4) sob `s_mux`, limpa `s_rodando` e `s_handle`.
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
 * - `s_sem_fim` (semáforo binário): tomado aqui; dado por `task_roda`.
 * - `s_periodo_ms`: lido sem trava (escrito apenas em `start`).
 *
 * @par Efeitos colaterais
 * `ESP_LOGE` se a task não terminar no prazo.
 *
 * @par Chamada por
 * Testes: test_fixture.c (`fixture_desmontar_tudo`) e test_task_roda.c.
 * Não é chamada pelo firmware de produção.
 */
esp_err_t task_roda_stop(void) {
    portENTER_CRITICAL(&s_mux);
    if (!s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_STATE;
    }
    s_parar = true;
    portEXIT_CRITICAL(&s_mux);

    /* A task só percebe o pedido ao despertar (até 1 período); o gancho de
     * teste pode alongar o ciclo: prazo = 3 períodos + folga. */
    const TickType_t prazo = MS_PARA_TICKS_CEIL(3U * s_periodo_ms + 200U);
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
 * - `s_mux` (`portMUX`): a cópia ocorre inteira sob a trava; `s_stats` é
 *   escrito por `stat_inc`, `registrar_ciclo` e `task_roda_start`.
 *
 * @par Chamada por
 * main.c: `imprimir_diagnostico` (contexto: task principal). Testes:
 * test_task_roda.c.
 */
esp_err_t task_roda_stats_obter(task_roda_stats_t *stats) {
    if (stats == NULL) { return ESP_ERR_INVALID_ARG; }
    portENTER_CRITICAL(&s_mux);
    *stats = s_stats;      /* cópia consistente: tudo sob a mesma trava */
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
 * test_task_roda.c.
 */
uint32_t task_roda_stack_livre_bytes(void) {
    portENTER_CRITICAL(&s_mux);
    const TaskHandle_t h = s_handle;
    portEXIT_CRITICAL(&s_mux);
    return (h == NULL) ? 0U : (uint32_t)uxTaskGetStackHighWaterMark(h);
}
