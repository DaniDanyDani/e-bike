/*
 * ============================================================================
 *  task_freio.c  -  Implementação da Task Freio
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Reage ao freio: decide quando ligar e desligar o carregador regenerativo
 *    (relé), registra o estado do freio no bike_state e avisa a Task
 *    Assistência das transições, para que ela corte o motor sem aguardar o
 *    próximo ciclo. A Task Freio é a dona única do relé do carregador e
 *    nunca altera o motor.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Task `task_freio` (prioridade `PRIO_FREIO` = 4, pilha
 *    `STACK_FREIO_BYTES` = 3072 bytes). Fluxo de cada iteração:
 *      1. Bloqueia na fila da ISR com timeout de `FREIO_REAVALIAR_MS`
 *         (100 ms).
 *      2. Se chegou evento: aguarda o contato assentar
 *         (`FREIO_ASSENTAR_MS`, 25 ms com o padrão) e esvazia a fila.
 *      3. Relê o pino (fonte da verdade), decide, aciona o relé, atualiza o
 *         estado e, se o freio mudou, avisa a Assistência.
 *    Não há espera ativa (*busy-wait*): a task só executa quando chega um
 *    evento ou quando o timeout vence. As funções da API executam no
 *    contexto da task chamadora.
 *
 *  RECURSOS COMPARTILHADOS
 *  +----------------------+-----------------------+--------------------------------+---------------------------------+--------------------------------+
 *  | Recurso              | Tipo                  | Quem escreve                   | Quem lê                         | Proteção                       |
 *  +----------------------+-----------------------+--------------------------------+---------------------------------+--------------------------------+
 *  | `s_cfg.fila_freio_   | fila (*queue*) de     | ISR `isr_entrada_digital`      | `task_freio` (`xQueueReceive`,  | primitiva do FreeRTOS          |
 *  | isr`                 | `sensors_evt_t`       | (sensors_irq.c)                | `xQueueReset`)                  |                                |
 *  | `s_cfg.fila_eventos` | fila de `evento_t`    | `enviar_evento` (Task Freio);  | Task Assistência                | primitiva do FreeRTOS; envio   |
 *  |                      |                       | Task Inclinação                |                                 | sem bloqueio (timeout 0)       |
 *  | bike_state           | estado da bicicleta   | `avaliar` (freio, carregador,  | `avaliar` (velocidade) e        | exclusão mútua (*mutex*) do    |
 *  |                      |                       | frenagens); demais tasks       | demais tasks                    | bike_state, timeout de 20 ms   |
 *  | `s_stats`            | `task_freio_stats_t`  | `stat_inc` (Task Freio),       | `task_freio_stats_obter`        | seção crítica `s_mux`          |
 *  |                      |                       | `task_freio_start` (zera)      |                                 | (`portMUX`)                    |
 *  | `s_rodando`,         | `bool` static         | `task_freio_start`,            | `parar_solicitado` (task),      | seção crítica `s_mux`          |
 *  | `s_parar`            |                       | `task_freio_stop`              | `task_freio_start`/`_stop`      |                                |
 *  | `s_handle`           | `TaskHandle_t` static | `task_freio_start`/`_stop`     | `task_freio_stack_livre_bytes`  | seção crítica `s_mux`          |
 *  | `s_cfg`              | `task_freio_cfg_t`    | `task_freio_start` (antes de   | `task_freio`, `enviar_evento`   | ordem: escrito antes de a task |
 *  |                      |                       | criar a task)                  |                                 | existir                        |
 *  | `s_sem_fim`          | semáforo binário      | `task_freio` (`give` ao sair)  | `task_freio_stop` (`take`);     | primitiva do FreeRTOS          |
 *  |                      | estático              |                                | `task_freio_start` (esvazia)    |                                |
 *  | relé do carregador   | atuador (actuators)   | `avaliar` (dono único)         | `avaliar`                       | dono único; `portMUX` interno  |
 *  |                      |                       |                                |                                 | do actuators                   |
 *  +----------------------+-----------------------+--------------------------------+---------------------------------+--------------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    - sensors_irq: `sensors_freio_acionado` (leitura do pino).
 *    - actuators : `actuators_carregador_set`,
 *                  `actuators_carregador_esta_ligado`.
 *    - bike_state: `bike_state_snapshot`, `bike_state_set_freio`,
 *                  `bike_state_incrementar_frenagens`.
 *    - Fila de eventos: `EVT_FREIO_ACIONADO` e `EVT_FREIO_SOLTO`.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - Nenhuma função deste arquivo pode ser chamada de ISR.
 *    - A task nunca bloqueia no envio à fila de eventos (timeout 0).
 *    - A task termina por conta própria (`vTaskDelete(NULL)`), nunca por
 *      exclusão externa.
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "actuators.h"
#include "bike_state.h"
#include "sensors_irq.h"
#include "task_freio.h"
#include "tasks_config.h"
#include "tasks_eventos.h"

/* ---------------------------------------------------------------------------
 * Identificador (TAG) do módulo no sistema de log. Constante; somente
 * leitura. Usado também pela fixture de teste em `esp_log_level_set`.
 *
 * Níveis de log (justificativa):
 *   ESP_LOGI : início e fim de frenagem e início da task (eventos raros e
 *              relevantes para o acompanhamento em execução).
 *   ESP_LOGW : evento descartado por fila cheia e `start` duplicado
 *              (degradação; o sistema continua).
 *   ESP_LOGE : falha de sensor, de atuador ou do bike_state, e término fora
 *              do prazo.
 *   As reavaliações periódicas não registram log: 10 por segundo
 *   inundariam o console.
 * ------------------------------------------------------------------------- */
static const char *TAG = "task_freio";

/* ---------------------------------------------------------------------------
 * Alocação estática da task.
 *
 * Justificativa de projeto: `xTaskCreate` (dinâmica) obtém o bloco de
 * controle (TCB) e a pilha do *heap* e pode falhar com o *heap* fragmentado
 * após longo tempo de operação. `xTaskCreateStatic` usa os buffers abaixo,
 * reservados na compilação: a criação não falha por falta de memória e o
 * consumo aparece no mapa de memória. Custo: o buffer existe mesmo com a
 * task parada, e o tamanho da pilha fica fixo no código. O alinhamento da
 * pilha segue a exigência do porte do FreeRTOS (`portBYTE_ALIGNMENT`).
 *   `s_tcb`  : bloco de controle; usado pelo kernel enquanto a task existe.
 *   `s_stack`: pilha; reutilizada a cada `task_freio_start`, somente depois
 *              de a task anterior ter sido removida pela task ociosa (IDLE).
 * ------------------------------------------------------------------------- */
static StaticTask_t s_tcb;
static StackType_t  s_stack[STACK_FREIO_BYTES] __attribute__((aligned(portBYTE_ALIGNMENT)));

/* ---------------------------------------------------------------------------
 * Semáforo binário estático de parada.
 *
 * Justificativa de projeto: o semáforo binário permite a `task_freio_stop`
 * bloquear, sem espera ativa, até a task sinalizar que saiu do laço e não
 * usa mais nenhum recurso. A alternativa incorreta, excluir a task de fora
 * com `vTaskDelete(handle)`, poderia interrompê-la com o mutex do
 * bike_state tomado, que ficaria preso indefinidamente.
 *   `s_sem_buf`: área de controle do semáforo, manipulada pelo kernel.
 *   `s_sem_fim`: criado no primeiro `task_freio_start` e nunca destruído;
 *                esvaziado em `task_freio_start`, dado por `task_freio` ao
 *                sair e tomado por `task_freio_stop`.
 * ------------------------------------------------------------------------- */
static StaticSemaphore_t s_sem_buf;
static SemaphoreHandle_t s_sem_fim = NULL;

/* ---------------------------------------------------------------------------
 * Estado de controle compartilhado entre a task e os chamadores da API.
 *
 * Justificativa de projeto: seção crítica `portMUX` (*spinlock*), e não
 * mutex, porque cada acesso é de poucas atribuições, sem log e sem chamada
 * bloqueante; o custo é menor e não há inversão de prioridade possível.
 *   `s_mux`    : protege `s_rodando`, `s_parar`, `s_handle` e `s_stats`.
 *   `s_rodando`: true entre `task_freio_start` (reserva) e o fim de
 *                `task_freio_stop`. Impede dois `start` simultâneos.
 *   `s_parar`  : pedido de término; escrito por `task_freio_stop`, lido
 *                pela task em `parar_solicitado`.
 *   `s_handle` : handle da task; escrito por `start` e `stop`, lido por
 *                `task_freio_stack_livre_bytes`.
 *   `s_stats`  : contadores; incrementados pela task (`stat_inc`), zerados
 *                por `start`, copiados por `task_freio_stats_obter`.
 *   `s_cfg`    : cópia da configuração. Escrita por `task_freio_start` sem
 *                trava, antes da criação da task; depois, apenas lida pela
 *                task. Um novo `start` só a reescreve após o `stop`.
 * ------------------------------------------------------------------------- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool               s_rodando = false;
static bool               s_parar   = false;
static TaskHandle_t       s_handle  = NULL;
static task_freio_stats_t s_stats;
static task_freio_cfg_t   s_cfg;   /* escrito antes de criar a task; depois, só lido */

/* ============================================================================
 *  Lógica pura
 * ========================================================================== */

/**
 * @brief Decide a ação sobre o carregador a partir do freio, do relé e da velocidade.
 *
 * A velocidade é considerada suficiente quando `velocidade_kmh >=
 * VELOCIDADE_MIN_REGEN_KMH` (5 km/h). Como qualquer comparação com NaN é
 * falsa, uma velocidade NaN é tratada como insuficiente (veículo parado),
 * o que é o lado seguro. Ordem de avaliação: primeiro a condição de ligar;
 * depois a de desligar (carregador ligado e freio solto ou velocidade
 * insuficiente); caso contrário, nenhuma ação.
 *
 * @param freio_acionado    true se o freio está acionado.
 * @param carregador_ligado true se o relé do carregador está ligado.
 * @param velocidade_kmh    Velocidade atual, em km/h (NaN admitido).
 * @return `FREIO_ACAO_LIGAR_CARREGADOR`, `FREIO_ACAO_DESLIGAR_CARREGADOR`
 *         ou `FREIO_ACAO_NENHUMA`.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante (função pura).
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * task_freio.c: `avaliar` (contexto: task `task_freio`). Testes:
 * test_task_freio.c (grupo `[logica]`).
 */
freio_acao_t task_freio_decidir(bool freio_acionado, bool carregador_ligado, float velocidade_kmh) {
    /* A forma afirmativa "v >= min" resulta falsa também para NaN (qualquer
     * comparação com NaN é falsa): velocidade inválida equivale a parado,
     * o lado seguro. */
    const bool velocidade_ok = (velocidade_kmh >= VELOCIDADE_MIN_REGEN_KMH);

    if (freio_acionado && velocidade_ok && !carregador_ligado) {
        return FREIO_ACAO_LIGAR_CARREGADOR;
    }
    if (carregador_ligado && (!freio_acionado || !velocidade_ok)) {
        return FREIO_ACAO_DESLIGAR_CARREGADOR;
    }
    return FREIO_ACAO_NENHUMA;
}

/* ============================================================================
 *  Auxiliares
 * ========================================================================== */

/**
 * @brief Incrementa um contador de `s_stats` dentro da seção crítica.
 *
 * @param campo Endereço de um campo de `s_stats` (pertence a este módulo).
 *
 * @par Contexto de execução
 * Task `task_freio`. Não bloqueia. Não pode ser chamada de ISR (usa
 * `portENTER_CRITICAL`, e não a variante `_ISR`).
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege `s_stats`, lido por
 *   `task_freio_stats_obter` e zerado por `task_freio_start`.
 *
 * @par Chamada por
 * task_freio.c: `enviar_evento`, `avaliar` (contexto: task `task_freio`).
 */
static void stat_inc(uint32_t *campo) {
    portENTER_CRITICAL(&s_mux);
    (*campo)++;
    portEXIT_CRITICAL(&s_mux);
}

/**
 * @brief Informa se `task_freio_stop` solicitou o término da task.
 *
 * @return true se o término foi solicitado.
 *
 * @par Contexto de execução
 * Task `task_freio`, a cada despertar. Não bloqueia.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a leitura de `s_parar`, escrito por
 *   `task_freio_start` e `task_freio_stop`.
 *
 * @par Chamada por
 * task_freio.c: `task_freio` (contexto: task).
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
 * Justificativa de projeto: o envio usa timeout 0. Se esta task
 * (prioridade 4) aguardasse espaço na fila consumida por uma task de
 * prioridade 3, o freio ficaria retido pela Assistência (inversão de
 * prioridade). Com a fila cheia, o evento é descartado, contado e
 * registrado; a reavaliação periódica e a leitura do bike_state pela
 * Assistência mantêm o estado correto.
 *
 * @param tipo `EVT_FREIO_ACIONADO` ou `EVT_FREIO_SOLTO`.
 *
 * @par Contexto de execução
 * Task `task_freio`. Não bloqueia.
 *
 * @par Recursos compartilhados
 * - fila `s_cfg.fila_eventos`: produtores Task Freio (aqui) e Task
 *   Inclinação; consumidor Task Assistência.
 * - `s_stats.eventos_descartados` via `stat_inc` (`s_mux`).
 *
 * @par Efeitos colaterais
 * `ESP_LOGW` quando o evento é descartado (degradação sem perda de
 * segurança).
 *
 * @par Chamada por
 * task_freio.c: `avaliar` (contexto: task `task_freio`).
 */
static void enviar_evento(evento_tipo_t tipo) {
    const evento_t e = { .tipo = tipo, .t_us = esp_timer_get_time() };
    if (xQueueSend(s_cfg.fila_eventos, &e, 0) != pdTRUE) {
        stat_inc(&s_stats.eventos_descartados);
        ESP_LOGW(TAG, "fila de eventos cheia: evento %d descartado", (int)tipo);
    }
}

/**
 * @brief Executa uma avaliação completa: lê o freio e o relé, decide, aciona o relé e registra.
 *
 * Ordem de operações: (1) lê o pino do freio; em falha, conta e retorna
 * sem agir; (2) lê o estado do relé; em falha, conta e retorna; (3) obtém
 * a velocidade do bike_state; se o snapshot falhar (timeout do mutex), a
 * velocidade assumida é 0 e o carregador não liga (lado seguro); (4) decide
 * com `task_freio_decidir` e, havendo ação, comanda o relé e relê o seu
 * estado real; (5) grava freio e carregador no bike_state somente se algo
 * mudou ou se o snapshot falhou; (6) na transição do freio, incrementa as
 * frenagens (somente no acionamento), registra log e envia o evento à
 * Assistência. O evento sai depois do ajuste do relé.
 *
 * @param freio_anterior Estado do freio na avaliação anterior (pertence à
 *                       task; variável local de `task_freio`); atualizado
 *                       na transição.
 *
 * @par Contexto de execução
 * Task `task_freio`. Bloqueante apenas nas chamadas ao bike_state (até
 * `BIKE_STATE_TIMEOUT_MS` = 20 ms cada) e ao actuators.
 *
 * @par Recursos compartilhados
 * - mutex do bike_state: tomado (dentro do bike_state) em
 *   `bike_state_snapshot`, `bike_state_set_freio` e
 *   `bike_state_incrementar_frenagens`, um de cada vez; nenhum outro mutex
 *   é mantido ao mesmo tempo.
 * - relé do carregador (actuators): comandado somente por esta task.
 * - `s_stats` via `stat_inc` (`s_mux`).
 * - fila `s_cfg.fila_eventos` via `enviar_evento`.
 *
 * @par Efeitos colaterais
 * GPIO do relé; `ESP_LOGI` no acionamento e na liberação do freio;
 * `ESP_LOGE` em falha de leitura do pino ou do relé, de comando do relé ou
 * de escrita no bike_state.
 *
 * @par Chamada por
 * task_freio.c: `task_freio` (contexto: task).
 */
static void avaliar(bool *freio_anterior) {
    stat_inc(&s_stats.reavaliacoes);

    bool acionado = false;
    if (sensors_freio_acionado(&acionado) != ESP_OK) {
        /* Sem leitura confiável do freio: nenhuma ação, estado mantido. */
        stat_inc(&s_stats.falhas);
        ESP_LOGE(TAG, "falha ao ler o pino do freio");
        return;
    }

    bool carregador = false;
    if (actuators_carregador_esta_ligado(&carregador) != ESP_OK) {
        stat_inc(&s_stats.falhas);
        ESP_LOGE(TAG, "falha ao ler o estado do carregador");
        return;
    }

    /* Com o bike_state indisponível (timeout do mutex), a velocidade
     * assumida é 0 e o carregador não liga: falha para o lado seguro. */
    estado_bicicleta_t est = {0};
    const bool snap_ok = (bike_state_snapshot(&est) == ESP_OK);
    const float velocidade = snap_ok ? est.velocidade_kmh : 0.0f;
    if (!snap_ok) {
        stat_inc(&s_stats.falhas);
    }

    const freio_acao_t acao = task_freio_decidir(acionado, carregador, velocidade);
    if (acao != FREIO_ACAO_NENHUMA) {
        const bool ligar = (acao == FREIO_ACAO_LIGAR_CARREGADOR);
        if (actuators_carregador_set(ligar) != ESP_OK) {
            stat_inc(&s_stats.falhas);
            ESP_LOGE(TAG, "falha ao acionar o carregador");
        }
        /* Relê o relé: registra-se o estado real do hardware. */
        if (actuators_carregador_esta_ligado(&carregador) != ESP_OK) {
            stat_inc(&s_stats.falhas);
        }
    }

    /* Escreve no estado somente se algo mudou (evita tomar o mutex a cada
     * 100 ms sem necessidade). */
    if (!snap_ok || est.freio_acionado != acionado || est.carregador_ligado != carregador) {
        if (bike_state_set_freio(acionado, carregador) != ESP_OK) {
            stat_inc(&s_stats.falhas);
            ESP_LOGE(TAG, "falha ao atualizar o bike_state");
        }
    }

    /* Transição do freio: contagem e aviso à Assistência. O relé já foi
     * ajustado acima; o evento só sai depois da ação. */
    if (acionado != *freio_anterior) {
        *freio_anterior = acionado;
        if (acionado) {
            if (bike_state_incrementar_frenagens() != ESP_OK) {
                stat_inc(&s_stats.falhas);
            }
            stat_inc(&s_stats.frenagens);
            ESP_LOGI(TAG, "freio ACIONADO (%.1f km/h, carregador %s)",
                     (double)velocidade, carregador ? "ligado" : "desligado");
            enviar_evento(EVT_FREIO_ACIONADO);
        } else {
            ESP_LOGI(TAG, "freio solto");
            enviar_evento(EVT_FREIO_SOLTO);
        }
    }
}

/* ============================================================================
 *  A task
 * ========================================================================== */

/**
 * @brief Corpo da Task Freio: aguarda eventos da ISR ou o timeout e reavalia o freio.
 *
 * A cada iteração: bloqueia em `xQueueReceive` por até
 * `FREIO_REAVALIAR_MS` (100 ms); verifica o pedido de término; se recebeu
 * evento, aguarda `FREIO_ASSENTAR_MS` com `vTaskDelay` e esvazia a fila com
 * `xQueueReset` (uma única releitura do pino cobre todos os ressaltos);
 * chama `avaliar`. Ao sair do laço, dá `s_sem_fim` e exclui a si mesma.
 * O estado do relé não é alterado na saída.
 *
 * @param arg Não utilizado (NULL).
 *
 * @par Contexto de execução
 * Task `task_freio`, prioridade `PRIO_FREIO` (4). Bloqueia na fila, no
 * assentamento e nas chamadas de `avaliar`.
 *
 * @par Recursos compartilhados
 * - fila `s_cfg.fila_freio_isr`: produtor ISR do freio
 *   (`isr_entrada_digital`, sensors_irq.c); consumidor única esta task.
 * - `s_parar` via `parar_solicitado` (`s_mux`).
 * - `s_sem_fim`: dado ao sair; tomado por `task_freio_stop`.
 * - Recursos de `avaliar` (mutex do bike_state, relé, fila de eventos).
 *
 * @par Chamada por
 * Kernel do FreeRTOS, a partir de `xTaskCreateStatic` em `task_freio_start`.
 */
static void task_freio(void *arg) {
    (void)arg;
    bool freio_anterior = false;
    sensors_evt_t evt;

    for (;;) {
        /* Justificativa de projeto: `xQueueReceive` com timeout mantém a
         * task bloqueada (sem consumir CPU) até chegar um evento ou vencer
         * `FREIO_REAVALIAR_MS`. A alternativa incorreta seria um laço de
         * leitura contínua do pino (*busy-wait*): a Task Freio, de
         * prioridade 4, nunca cederia a CPU, a task ociosa (IDLE) não
         * executaria e o *watchdog* dispararia. */
        const BaseType_t recebeu = xQueueReceive(s_cfg.fila_freio_isr, &evt,
                                                 pdMS_TO_TICKS(FREIO_REAVALIAR_MS));
        if (parar_solicitado()) {
            break;
        }

        if (recebeu == pdTRUE) {
            /* Aguarda o contato assentar (`vTaskDelay` bloqueia, não gira) e
             * esvazia a fila: uma única releitura do pino cobre todos os
             * ressaltos. O esvaziamento ocorre antes da leitura: um evento
             * que chegue depois dele é tratado na iteração seguinte, sem
             * perda. */
            vTaskDelay(MS_PARA_TICKS_CEIL(FREIO_ASSENTAR_MS));
            xQueueReset(s_cfg.fila_freio_isr);
        }
        avaliar(&freio_anterior);
    }

    /* A task termina por conta própria: a exclusão externa poderia
     * interrompê-la com o mutex do bike_state tomado, que ficaria preso. */
    xSemaphoreGive(s_sem_fim);
    vTaskDelete(NULL);       /* NULL = a própria task */
}

/* ============================================================================
 *  API
 * ========================================================================== */

/**
 * @brief Valida a configuração, zera as estatísticas e cria a Task Freio.
 *
 * Ordem de operações: (1) valida `cfg` e as filas; (2) sob `s_mux`, recusa
 * se `s_rodando` e, caso contrário, reserva (`s_rodando = true`), limpa
 * `s_parar` e zera `s_stats`; (3) copia `cfg` para `s_cfg`; (4) cria
 * `s_sem_fim` na primeira chamada e o esvazia; (5) cria a task com
 * `xTaskCreateStatic` e publica o handle sob `s_mux`. O estado do relé não
 * é alterado aqui.
 *
 * @param cfg Configuração (pertence ao chamador; copiada para `s_cfg`).
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_ARG se `cfg`, `fila_freio_isr`
 *         ou `fila_eventos` for NULL; ESP_ERR_INVALID_STATE se a task já
 *         estiver em execução.
 *
 * @par Contexto de execução
 * Qualquer task (em produção, `app_main`, na partida). Não bloqueia. Não
 * pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege `s_rodando`, `s_parar`, `s_stats`,
 *   `s_handle`; também tomado por `task_freio_stop`, `stat_inc`,
 *   `parar_solicitado`, `task_freio_stats_obter` e
 *   `task_freio_stack_livre_bytes`.
 * - `s_cfg`: escrito sem trava, antes de a task existir.
 * - `s_sem_fim`: criado (uma vez) e esvaziado.
 *
 * @par Efeitos colaterais
 * Cria a task; `ESP_LOGI` com prioridade, pilha e período de reavaliação;
 * `ESP_LOGW` em `start` duplicado.
 *
 * @par Chamada por
 * main.c: `app_main` (contexto: task principal). Testes:
 * test_task_freio.c (grupos `[hw]` e `[integ]`).
 */
esp_err_t task_freio_start(const task_freio_cfg_t *cfg) {
    if (cfg == NULL || cfg->fila_freio_isr == NULL || cfg->fila_eventos == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_mux);
    if (s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "start chamado com a task ja rodando");
        return ESP_ERR_INVALID_STATE;
    }
    s_rodando = true;          /* reserva imediata: duas chamadas simultâneas não passam */
    s_parar   = false;
    s_stats   = (task_freio_stats_t){0};
    portEXIT_CRITICAL(&s_mux);

    s_cfg = *cfg;
    if (s_sem_fim == NULL) {
        s_sem_fim = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    }
    (void)xSemaphoreTake(s_sem_fim, 0);     /* descarta sinal de execução anterior */

    /* Só devolveria NULL se algum buffer fosse NULL: não depende do heap. */
    const TaskHandle_t h = xTaskCreateStatic(task_freio, "task_freio",
                                             sizeof(s_stack) / sizeof(s_stack[0]),
                                             NULL, PRIO_FREIO, s_stack, &s_tcb);
    portENTER_CRITICAL(&s_mux);
    s_handle = h;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "iniciada (prio %d, pilha %u bytes, reavalia a cada %u ms)",
             PRIO_FREIO, (unsigned)STACK_FREIO_BYTES, (unsigned)FREIO_REAVALIAR_MS);
    return ESP_OK;
}

/**
 * @brief Solicita o término da Task Freio e aguarda a confirmação.
 *
 * Ordem de operações: (1) sob `s_mux`, recusa se a task não estiver em
 * execução e marca `s_parar`; (2) aguarda `s_sem_fim` por até
 * 3 x `FREIO_REAVALIAR_MS` + `FREIO_ASSENTAR_MS` (325 ms com o padrão): a
 * task percebe o pedido no próximo despertar (no máximo 100 ms) e pode
 * estar no meio de um assentamento; (3) aguarda 30 ms para a task ociosa
 * (IDLE) liberar o TCB, pois reutilizar `s_tcb`/`s_stack` antes disso
 * corromperia o kernel; (4) sob `s_mux`, limpa `s_rodando` e `s_handle`.
 * O relé do carregador não é desligado aqui.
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
 * - `s_sem_fim` (semáforo binário): tomado aqui; dado por `task_freio`.
 *
 * @par Efeitos colaterais
 * `ESP_LOGE` se a task não terminar no prazo.
 *
 * @par Chamada por
 * Testes: test_fixture.c (`fixture_desmontar_tudo`) e test_task_freio.c.
 * Não é chamada pelo firmware de produção.
 */
esp_err_t task_freio_stop(void) {
    portENTER_CRITICAL(&s_mux);
    if (!s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_STATE;
    }
    s_parar = true;
    portEXIT_CRITICAL(&s_mux);

    /* A task percebe o pedido no próximo despertar (no máximo
     * FREIO_REAVALIAR_MS) e pode estar no meio de um assentamento:
     * prazo = 3 ciclos + assentamento. */
    const TickType_t prazo = MS_PARA_TICKS_CEIL(3U * FREIO_REAVALIAR_MS + FREIO_ASSENTAR_MS);
    if (xSemaphoreTake(s_sem_fim, prazo) != pdTRUE) {
        ESP_LOGE(TAG, "task nao terminou no prazo");
        return ESP_ERR_TIMEOUT;
    }
    /* A task já deu o sinal e está sendo excluída; a task ociosa (IDLE)
     * ainda precisa liberar o bloco de controle. Reutilizar s_tcb/s_stack
     * antes disso corromperia o kernel: aguardam-se alguns ticks. */
    vTaskDelay(MS_PARA_TICKS_CEIL(30U));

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
 * - `s_mux` (`portMUX`): a cópia de `s_stats` ocorre inteira sob a trava;
 *   `s_stats` é escrito por `stat_inc` (task) e por `task_freio_start`.
 *
 * @par Chamada por
 * main.c: `imprimir_diagnostico` (contexto: task principal). Testes:
 * test_task_freio.c.
 */
esp_err_t task_freio_stats_obter(task_freio_stats_t *stats) {
    if (stats == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_mux);
    *stats = s_stats;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

/**
 * @brief Devolve a menor sobra de pilha já observada da task, em bytes.
 *
 * @return Sobra mínima em bytes (`uxTaskGetStackHighWaterMark`); 0 se a
 *         task não existir.
 *
 * @par Contexto de execução
 * Qualquer task. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a leitura de `s_handle`, escrito por
 *   `task_freio_start` e `task_freio_stop`.
 *
 * @par Chamada por
 * main.c: `imprimir_diagnostico` (contexto: task principal). Testes:
 * test_task_freio.c.
 */
uint32_t task_freio_stack_livre_bytes(void) {
    portENTER_CRITICAL(&s_mux);
    const TaskHandle_t h = s_handle;
    portEXIT_CRITICAL(&s_mux);
    /* No ESP-IDF, `uxTaskGetStackHighWaterMark` devolve bytes, pois
     * `StackType_t` tem 1 byte neste porte. */
    return (h == NULL) ? 0U : (uint32_t)uxTaskGetStackHighWaterMark(h);
}
