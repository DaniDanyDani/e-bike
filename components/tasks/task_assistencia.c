/*
 * ============================================================================
 *  task_assistencia.c  -  Regras de intertravamento e Task Assistência
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Decide e comanda a assistência ao pedal. Este módulo é o único que
 *    comanda o motor e o alerta: a task (`task_assistencia`) a cada ciclo e
 *    na saída, e `task_assistencia_start`, que leva ambos ao estado seguro
 *    antes de criar a task. A Task Freio comanda apenas o relé do
 *    carregador e nunca o motor. O arquivo tem duas partes:
 *      1. Lógica pura: `assistencia_decidir` (a tabela de regras), sem
 *         hardware e sem estado global, testável isoladamente.
 *      2. A task: laço de espera na fila com prazo, combinado a um ciclo
 *         periódico de `ASSIST_PERIODO_MS` (50 ms).
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Task `task_assistencia` (prioridade `PRIO_ASSISTENCIA` = 3, pilha
 *    `STACK_ASSISTENCIA_BYTES` = 4096 bytes). A task desperta por evento
 *    (freio ou inclinação), quando reavalia apenas a segurança, ou pelo fim
 *    do ciclo periódico, quando amostra o botão, lê a temperatura a cada
 *    `ASSIST_TEMP_PERIODO_MS` (1000 ms), avança a rampa e publica o estado.
 *    As funções da API executam no contexto da task chamadora.
 *
 *  RECURSOS COMPARTILHADOS
 *  +----------------------+-------------------------+--------------------------------+---------------------------------+--------------------------------+
 *  | Recurso              | Tipo                    | Quem escreve                   | Quem lê                         | Proteção                       |
 *  +----------------------+-------------------------+--------------------------------+---------------------------------+--------------------------------+
 *  | `s_cfg.fila_eventos` | fila (*queue*) de       | Task Freio, Task Inclinação    | `task_assistencia` (despertar), | primitiva do FreeRTOS          |
 *  |                      | `evento_t`              |                                | `esvaziar_filas`                |                                |
 *  | `s_cfg.fila_botao`   | fila de `sensors_evt_t` | ISR `isr_entrada_digital`      | `esvaziar_filas` (apenas        | primitiva do FreeRTOS          |
 *  |                      |                         | (sensors_irq.c)                | contagem)                       |                                |
 *  | bike_state           | estado da bicicleta     | `amostrar_botao`,              | `avaliar` (freio, inclinação,   | exclusão mútua (*mutex*) do    |
 *  |                      |                         | `amostrar_temperatura`,        | carregador, velocidade)         | bike_state, timeout de 20 ms   |
 *  |                      |                         | `avaliar`, saída da task       |                                 |                                |
 *  | motor (PWM) e alerta | atuadores (actuators)   | `avaliar`, saída da task,      | `avaliar` (duty real)           | dono único (este módulo);      |
 *  |                      |                         | `task_assistencia_start`       |                                 | `portMUX` interno do actuators |
 *  | `s_stats`            | `task_assistencia_      | `stat_inc`, `task_assistencia` | `task_assistencia_stats_obter`  | seção crítica `s_mux`          |
 *  |                      | stats_t`                | (task); `start` (zera)         |                                 | (`portMUX`)                    |
 *  | `s_rodando`,         | `bool` static           | `task_assistencia_start`,      | `parar_solicitado` (task),      | seção crítica `s_mux`          |
 *  | `s_parar`            |                         | `task_assistencia_stop`        | `start`/`stop`                  |                                |
 *  | `s_handle`           | `TaskHandle_t` static   | `start`/`stop`                 | `task_assistencia_stack_livre_  | seção crítica `s_mux`          |
 *  |                      |                         |                                | bytes`                          |                                |
 *  | `s_cfg`,             | static                  | `task_assistencia_start`       | task e auxiliares; `stop`       | ordem: escritos antes de a     |
 *  | `s_periodo_ms`,      |                         | (antes de criar a task)        | (`s_periodo_ms`)                | task existir                   |
 *  | `s_temp_periodo_ms`  |                         |                                |                                 |                                |
 *  | `s_sem_fim`          | semáforo binário        | `task_assistencia` (`give`)    | `task_assistencia_stop` (`take`)| primitiva do FreeRTOS          |
 *  |                      | estático                |                                | `start` (esvazia)               |                                |
 *  +----------------------+-------------------------+--------------------------------+---------------------------------+--------------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    - actuators : `actuators_motor_set_duty_pct`,
 *                  `actuators_motor_get_duty_pct`, `actuators_alerta_set`,
 *                  `actuators_rampa_proximo_passo` (função pura).
 *    - sensors   : `sensors_temperatura_ler`, `sensors_debounce_init`,
 *                  `sensors_debounce_passo`.
 *    - sensors_irq: `sensors_botao_pressionado`.
 *    - bike_state: `bike_state_snapshot`, `bike_state_set_assistencia`,
 *                  `bike_state_set_assistencia_solicitada`,
 *                  `bike_state_set_temperatura`.
 *    - Kconfig: `CONFIG_BIKE_ASSIST_*`, `CONFIG_BIKE_TEMP_*`.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - As funções da API não podem ser chamadas de ISR.
 *    - Nenhum outro módulo do firmware deve comandar o motor ou o alerta.
 *    - Os cortes das regras 1 a 7 não usam rampa; as regras 8 a 10 usam
 *      rampa (subida na regra 9; descida nas regras 8 e 10).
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

#include "actuators.h"
#include "bike_state.h"
#include "sensors.h"
#include "sensors_irq.h"
#include "task_assistencia.h"
#include "tasks_config.h"
#include "tasks_eventos.h"

/* ---------------------------------------------------------------------------
 * Identificador (TAG) do módulo no sistema de log. Constante; somente
 * leitura. Usado também pela fixture de teste em `esp_log_level_set`.
 *
 * Níveis de log (justificativa):
 *   ESP_LOGI : mudança do motivo da decisão (rara; constitui o histórico
 *              do que o motor fez) e início da task.
 *   ESP_LOGW : `start` duplicado.
 *   ESP_LOGE : falha ao comandar o motor ou ao levá-lo ao estado seguro
 *              (situação que poderia manter o motor ligado indevidamente)
 *              e término fora do prazo.
 *   Nenhum log é emitido a cada ciclo.
 * ------------------------------------------------------------------------- */
static const char *TAG = "task_assistencia";

/* ---------------------------------------------------------------------------
 * Verificações em tempo de compilação.
 *   - Período múltiplo do tique (exigência da temporização periódica).
 *   - Período da temperatura múltiplo do período do ciclo (a leitura ocorre
 *     a cada N ciclos).
 *   - Temperatura de retomada menor que o limite (histerese térmica).
 *   - Período mínimo maior que um tique: caso contrário, um valor abaixo do
 *     mínimo poderia ser confundido com 0, que significa "usar o padrão".
 * ------------------------------------------------------------------------- */
_Static_assert((ASSIST_PERIODO_MS % portTICK_PERIOD_MS) == 0U, "periodo deve ser multiplo do tick");
_Static_assert((ASSIST_TEMP_PERIODO_MS % ASSIST_PERIODO_MS) == 0U, "periodo da temperatura deve ser multiplo do periodo");
_Static_assert(CONFIG_BIKE_TEMP_RETOMADA_C < CONFIG_BIKE_TEMP_LIMITE_C, "retomada deve ser menor que o limite (histerese)");
_Static_assert(ASSIST_PERIODO_MIN_MS > portTICK_PERIOD_MS, "o minimo deve ser maior que 1 tick; senao 'abaixo do minimo' vira 0, que significa padrao");

/* ============================================================================
 *  Lógica pura
 * ========================================================================== */

/**
 * @brief Monta os parâmetros das regras a partir das opções do Kconfig.
 *
 * @return Parâmetros: duty alvo e passos de rampa (%), limite e histerese
 *         de velocidade (km/h), proteção térmica (`ASSIST_PROTECAO_TERMICA`),
 *         limite e retomada de temperatura (graus Celsius).
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * task_assistencia.c: `task_assistencia` (contexto: task, uma vez na
 * inicialização).
 */
assist_params_t assistencia_params_padrao(void) {
    const assist_params_t p = {
        .duty_alvo_pct     = CONFIG_BIKE_ASSIST_DUTY_ALVO_PCT,
        .passo_subida_pct  = CONFIG_BIKE_ASSIST_PASSO_SUBIDA_PCT,
        .passo_descida_pct = CONFIG_BIKE_ASSIST_PASSO_DESCIDA_PCT,
        .vel_limite_kmh    = (float)CONFIG_BIKE_ASSIST_VEL_LIMITE_KMH,
        .vel_histerese_kmh = (float)CONFIG_BIKE_ASSIST_VEL_HISTERESE_KMH,
        .protecao_termica  = ASSIST_PROTECAO_TERMICA,
        .temp_limite_c     = (float)CONFIG_BIKE_TEMP_LIMITE_C,
        .temp_retomada_c   = (float)CONFIG_BIKE_TEMP_RETOMADA_C,
    };
    return p;
}

/**
 * @brief Inicializa a memória de partida: rearme pendente, sem bloqueio térmico nem de velocidade.
 *
 * Com o rearme pendente, um botão já pressionado na partida não liga o
 * motor: é preciso soltá-lo antes.
 *
 * @param m Memória (pertence ao chamador); NULL é ignorado.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (apenas `*m`).
 *
 * @par Chamada por
 * task_assistencia.c: `task_assistencia` (contexto: task, na
 * inicialização). Testes: test_task_assistencia.c (grupo `[logica]`).
 */
void assistencia_memoria_init(assist_memoria_t *m) {
    if (m == NULL) { return; }
    m->rearme_pendente   = true;    /* botão pressionado na partida não liga o motor */
    m->termico_bloqueado = false;
    m->vel_bloqueada     = false;
}

/**
 * @brief Produz a saída de bloqueio das regras 1 a 6: corte imediato e rearme pendente.
 *
 * @param m      Memória (pertence ao chamador; `rearme_pendente` passa a true).
 * @param motivo Motivo do bloqueio.
 * @param alerta true se o alerta deve ser ligado.
 * @return Saída com duty 0, modo `ASSIST_MODO_CORTE`, `alerta` e `motivo`.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (apenas `*m`).
 *
 * @par Chamada por
 * task_assistencia.c: `assistencia_decidir`.
 */
static assist_saida_t bloqueio(assist_memoria_t *m, assist_motivo_t motivo, bool alerta) {
    m->rearme_pendente = true;
    return (assist_saida_t){ .duty_alvo_pct = 0, .modo = ASSIST_MODO_CORTE,
                             .alerta = alerta, .motivo = motivo };
}

/**
 * @brief Aplica a tabela de regras de intertravamento e atualiza a memória.
 *
 * Etapa 0, ponteiros: qualquer ponteiro NULL resulta em corte com motivo
 * `ASSIST_MOTIVO_ESTADO_INDISPONIVEL`, sem alerta e sem alterar a memória.
 *
 * Etapa 1, histereses (atualizadas antes das regras, em todas as chamadas):
 * - Térmica: com a proteção desligada, `termico_bloqueado` = false. Com a
 *   proteção ligada e temperatura válida (`temp_valida` e não NaN):
 *   temp >= `temp_limite_c` bloqueia; temp <= `temp_retomada_c` libera;
 *   entre os dois, o estado é mantido. Com temperatura inválida, o estado
 *   anterior é mantido.
 * - Velocidade: v >= `vel_limite_kmh` (ou NaN) bloqueia; v <=
 *   `vel_limite_kmh` - `vel_histerese_kmh` libera; entre os dois, mantém.
 *
 * Etapa 2, regras em ordem de prioridade decrescente; a primeira que se
 * aplica determina a saída:
 * 1. Estado indisponível (`!estado_valido`): corte, sem alerta. O snapshot
 *    do bike_state falhou; os demais campos não são confiáveis.
 * 2. Freio acionado: corte, sem alerta. Vence as regras 3 a 10.
 * 3. Inclinação perigosa: corte; alerta somente se o botão estiver
 *    pressionado (o condutor tenta assistência com a bicicleta caída).
 * 4. Carregador ligado: corte, sem alerta. Motor e carregador nunca atuam
 *    juntos.
 * 5. Temperatura alta (proteção ligada e `termico_bloqueado`): corte com
 *    alerta. Avaliada antes da regra 6: o bloqueio térmico persiste mesmo
 *    que a leitura se torne inválida.
 * 6. Temperatura inválida (proteção ligada e leitura inválida ou NaN):
 *    corte com alerta (sensor com defeito).
 *    As regras 1 a 6 usam `bloqueio`, que marca `rearme_pendente`.
 * 7. Rearme pendente: se o botão estiver solto, o rearme é concluído e a
 *    avaliação prossegue; se estiver pressionado, corte sem alerta. Impede
 *    que o motor ligue sozinho quando a condição de bloqueio desaparece
 *    com o botão ainda pressionado (e na partida).
 * 8. Velocidade bloqueada (`vel_bloqueada`): rampa até 0, sem alerta.
 * 9. Botão pressionado: rampa até `duty_alvo_pct`.
 * 10. Botão solto: rampa até 0.
 * As regras 8 a 10 usam `ASSIST_MODO_RAMPA` e não exigem rearme.
 *
 * @param e Entradas (somente leitura).
 * @param m Memória entre ciclos (pertence ao chamador; atualizada).
 * @param p Parâmetros (somente leitura).
 * @return Decisão (alvo de duty em %, modo, alerta e motivo).
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante se cada chamador usar sua
 * própria memória.
 *
 * @par Recursos compartilhados
 * Nenhum (apenas `*m`, que pertence à task chamadora).
 *
 * @par Chamada por
 * task_assistencia.c: `avaliar` (contexto: task `task_assistencia`).
 * Testes: test_task_assistencia.c (grupo `[logica]`, um teste por regra).
 */
assist_saida_t assistencia_decidir(const assist_entrada_t *e, assist_memoria_t *m, const assist_params_t *p) {
    /* Ponteiro nulo é erro do chamador: falha para o lado seguro. */
    if (e == NULL || m == NULL || p == NULL) {
        return (assist_saida_t){ .duty_alvo_pct = 0, .modo = ASSIST_MODO_CORTE,
                                 .alerta = false, .motivo = ASSIST_MOTIVO_ESTADO_INDISPONIVEL };
    }

    /* --- Histereses (atualizadas antes das regras) ----------------------- */

    /* Temperatura NaN conta como inválida (qualquer comparação com NaN é falsa). */
    const bool temp_ok = e->temp_valida && !isnan(e->temp_c);
    if (!p->protecao_termica) {
        m->termico_bloqueado = false;
    } else if (temp_ok) {
        if (e->temp_c >= p->temp_limite_c) {
            m->termico_bloqueado = true;
        } else if (e->temp_c <= p->temp_retomada_c) {
            m->termico_bloqueado = false;          /* entre os dois: mantém */
        }
    }

    /* A forma negada "!(v < limite)" também captura NaN: velocidade inválida bloqueia. */
    if (!(e->velocidade_kmh < p->vel_limite_kmh)) {
        m->vel_bloqueada = true;
    } else if (e->velocidade_kmh <= p->vel_limite_kmh - p->vel_histerese_kmh) {
        m->vel_bloqueada = false;
    }

    /* --- Regras 1 a 6: bloqueios (cortam e exigem rearme) ------------------ */
    if (!e->estado_valido) { return bloqueio(m, ASSIST_MOTIVO_ESTADO_INDISPONIVEL, false); }
    if (e->freio)          { return bloqueio(m, ASSIST_MOTIVO_FREIO, false); }
    if (e->inclinada)      { return bloqueio(m, ASSIST_MOTIVO_INCLINACAO, e->botao); }
    if (e->carregador)     { return bloqueio(m, ASSIST_MOTIVO_CARREGADOR, false); }
    if (p->protecao_termica && m->termico_bloqueado) { return bloqueio(m, ASSIST_MOTIVO_TEMPERATURA, true); }
    if (p->protecao_termica && !temp_ok)             { return bloqueio(m, ASSIST_MOTIVO_TEMP_INVALIDA, true); }

    /* --- Regra 7: rearme ---------------------------------------------------
     * Após um bloqueio (ou a partida), soltar o botão é obrigatório. Sem
     * esta regra, o desaparecimento da condição de bloqueio com o botão
     * pressionado faria o motor ligar sem nova ação do condutor. */
    if (m->rearme_pendente) {
        if (!e->botao) {
            m->rearme_pendente = false;            /* botão solto: rearmado */
        } else {
            return (assist_saida_t){ .duty_alvo_pct = 0, .modo = ASSIST_MODO_CORTE,
                                     .alerta = false, .motivo = ASSIST_MOTIVO_REARME };
        }
    }

    /* --- Regras 8 a 10: operação normal (com rampa) ------------------------ */
    assist_saida_t s = { .duty_alvo_pct = 0, .modo = ASSIST_MODO_RAMPA,
                         .alerta = false, .motivo = ASSIST_MOTIVO_BOTAO_SOLTO };
    if (m->vel_bloqueada) {
        s.motivo = ASSIST_MOTIVO_VELOCIDADE;
    } else if (e->botao) {
        s.duty_alvo_pct = p->duty_alvo_pct;
        s.motivo = ASSIST_MOTIVO_ASSISTINDO;
    }
    return s;
}

/**
 * @brief Devolve o texto ASCII de um motivo, usado no log de mudança de motivo.
 *
 * @param motivo Motivo.
 * @return Texto constante em memória somente de leitura; "nenhum" para
 *         `ASSIST_MOTIVO_NENHUM` e valores fora da tabela.
 *
 * @par Contexto de execução
 * Qualquer contexto. Não bloqueia. Reentrante.
 *
 * @par Recursos compartilhados
 * Nenhum.
 *
 * @par Chamada por
 * task_assistencia.c: `avaliar` (contexto: task). Testes:
 * test_task_assistencia.c (grupo `[logica]`).
 */
const char *assistencia_motivo_str(assist_motivo_t motivo) {
    switch (motivo) {
    case ASSIST_MOTIVO_ESTADO_INDISPONIVEL: return "estado indisponivel";
    case ASSIST_MOTIVO_FREIO:               return "freio";
    case ASSIST_MOTIVO_INCLINACAO:          return "inclinacao perigosa";
    case ASSIST_MOTIVO_CARREGADOR:          return "carregador ligado";
    case ASSIST_MOTIVO_TEMPERATURA:         return "temperatura alta";
    case ASSIST_MOTIVO_TEMP_INVALIDA:       return "sensor de temperatura invalido";
    case ASSIST_MOTIVO_REARME:              return "aguardando soltar o botao";
    case ASSIST_MOTIVO_VELOCIDADE:          return "velocidade acima do limite";
    case ASSIST_MOTIVO_ASSISTINDO:          return "assistindo";
    case ASSIST_MOTIVO_BOTAO_SOLTO:         return "botao solto";
    default:                                return "nenhum";
    }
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
 *                       `task_assistencia_stop`, esvaziado por `start`.
 * ------------------------------------------------------------------------- */
static StaticTask_t s_tcb;
static StackType_t  s_stack[STACK_ASSISTENCIA_BYTES] __attribute__((aligned(portBYTE_ALIGNMENT)));
static StaticSemaphore_t s_sem_buf;
static SemaphoreHandle_t s_sem_fim = NULL;

/* ---------------------------------------------------------------------------
 * Estado de controle compartilhado entre a task e os chamadores da API
 * (mesma justificativa do `portMUX` da Task Freio).
 *   `s_mux`            : protege `s_rodando`, `s_parar`, `s_handle` e
 *                        `s_stats`.
 *   `s_rodando`        : true entre `start` e o fim de `stop`.
 *   `s_parar`          : pedido de término; lido em `parar_solicitado`.
 *   `s_handle`         : handle da task; lido por
 *                        `task_assistencia_stack_livre_bytes`.
 *   `s_stats`          : contadores; escritos pela task, zerados por
 *                        `start`, copiados por `task_assistencia_stats_obter`.
 *   `s_cfg`            : cópia da configuração; escrita por `start` antes de
 *                        criar a task, depois apenas lida.
 *   `s_periodo_ms`     : período do ciclo, em ms; escrito por `start`
 *                        antes de criar a task; lido pela task e por `stop`.
 *   `s_temp_periodo_ms`: período da leitura de temperatura, em ms; escrito
 *                        por `start` antes de criar a task; lido pela task.
 * ------------------------------------------------------------------------- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool                     s_rodando = false;
static bool                     s_parar   = false;
static TaskHandle_t             s_handle  = NULL;
static task_assistencia_stats_t s_stats;
static task_assistencia_cfg_t   s_cfg;
static uint32_t                 s_periodo_ms      = ASSIST_PERIODO_MS;
static uint32_t                 s_temp_periodo_ms = ASSIST_TEMP_PERIODO_MS;

/**
 * @brief Incrementa um contador de `s_stats` dentro da seção crítica.
 *
 * @param campo Endereço de um campo de `s_stats`.
 *
 * @par Contexto de execução
 * Task `task_assistencia`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege `s_stats`, lido por
 *   `task_assistencia_stats_obter` e zerado por `task_assistencia_start`.
 *
 * @par Chamada por
 * task_assistencia.c: `esvaziar_filas`, `amostrar_botao`,
 * `amostrar_temperatura`, `avaliar`, `task_assistencia` (contexto: task).
 */
static void stat_inc(uint32_t *campo) {
    portENTER_CRITICAL(&s_mux);
    (*campo)++;
    portEXIT_CRITICAL(&s_mux);
}

/**
 * @brief Informa se `task_assistencia_stop` solicitou o término da task.
 *
 * @return true se o término foi solicitado.
 *
 * @par Contexto de execução
 * Task `task_assistencia`, a cada despertar. Não bloqueia.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a leitura de `s_parar`.
 *
 * @par Chamada por
 * task_assistencia.c: `task_assistencia` (contexto: task).
 */
static bool parar_solicitado(void) {
    portENTER_CRITICAL(&s_mux);
    const bool p = s_parar;
    portEXIT_CRITICAL(&s_mux);
    return p;
}

/* ---------------------------------------------------------------------------
 * Contexto local da task: variável local de `task_assistencia`, passada por
 * ponteiro aos passos do ciclo. Nenhum outro contexto o acessa (sem
 * globais, sem trava).
 *   `mem`            : memória das regras (rearme e histereses).
 *   `filtro_botao`   : filtro anti-ressalto do botão.
 *   `botao`          : último valor filtrado do botão.
 *   `botao_publicado`: último valor gravado com sucesso no bike_state.
 *   `alerta`         : último estado comandado com sucesso ao alerta.
 *   `duty_publicado` : último duty gravado com sucesso no bike_state (%).
 *   `temp_valida`    : há leitura de temperatura confiável (false até a
 *                      primeira leitura bem-sucedida).
 *   `temp_c`         : última temperatura lida, em graus Celsius.
 *   `falhas_temp`    : leituras de temperatura falhas consecutivas.
 *   `motivo_anterior`: motivo da decisão anterior (para o log de mudança).
 * ------------------------------------------------------------------------- */
typedef struct {
    assist_memoria_t   mem;
    sensors_debounce_t filtro_botao;
    bool               botao;             /* botão filtrado                   */
    bool               botao_publicado;
    bool               alerta;            /* último estado comandado          */
    uint8_t            duty_publicado;
    bool               temp_valida;
    float              temp_c;
    uint8_t            falhas_temp;
    assist_motivo_t    motivo_anterior;
} ctx_t;

/* ============================================================================
 *  Passos do ciclo
 * ========================================================================== */

/**
 * @brief Esvazia as filas de eventos e do botão sem bloquear, apenas contando os itens.
 *
 * O conteúdo dos itens não é usado: os níveis são relidos do bike_state e
 * do pino do botão. O esvaziamento impede que as filas fiquem cheias e
 * provoquem descartes nos produtores.
 *
 * @par Contexto de execução
 * Task `task_assistencia`, no ciclo periódico. Não bloqueia (timeout 0).
 *
 * @par Recursos compartilhados
 * - fila `s_cfg.fila_eventos`: produtores Task Freio e Task Inclinação;
 *   consumidor esta task (aqui e em `task_assistencia`).
 * - fila `s_cfg.fila_botao`: produtor ISR do botão; consumidor esta task.
 * - `s_stats.eventos_recebidos`, `s_stats.eventos_botao` via `stat_inc`.
 *
 * @par Chamada por
 * task_assistencia.c: `task_assistencia` (contexto: task).
 */
static void esvaziar_filas(void) {
    evento_t ev;
    while (xQueueReceive(s_cfg.fila_eventos, &ev, 0) == pdTRUE) {
        stat_inc(&s_stats.eventos_recebidos);
    }
    sensors_evt_t eb;
    while (xQueueReceive(s_cfg.fila_botao, &eb, 0) == pdTRUE) {
        stat_inc(&s_stats.eventos_botao);
    }
}

/**
 * @brief Lê o botão, aplica o filtro anti-ressalto e publica mudanças no bike_state.
 *
 * O filtro exige `ASSIST_BOTAO_AMOSTRAS` (2) leituras iguais consecutivas.
 * Em falha de leitura, conta a falha e mantém o último valor filtrado. A
 * publicação (`assistencia_solicitada`) é repetida no ciclo seguinte se a
 * gravação falhar.
 *
 * @param c Contexto da task (local a `task_assistencia`).
 *
 * @par Contexto de execução
 * Task `task_assistencia`, no ciclo periódico. Bloqueia apenas no mutex do
 * bike_state (até 20 ms), quando há mudança.
 *
 * @par Recursos compartilhados
 * - GPIO do botão (leitura via `sensors_botao_pressionado`).
 * - mutex do bike_state: tomado em `bike_state_set_assistencia_solicitada`.
 * - `s_stats.falhas` via `stat_inc`.
 *
 * @par Chamada por
 * task_assistencia.c: `task_assistencia` (contexto: task).
 */
static void amostrar_botao(ctx_t *c) {
    bool bruto = false;
    if (sensors_botao_pressionado(&bruto) != ESP_OK) {
        stat_inc(&s_stats.falhas);          /* mantém o último valor filtrado */
        return;
    }
    c->botao = sensors_debounce_passo(&c->filtro_botao, bruto, ASSIST_BOTAO_AMOSTRAS);
    if (c->botao != c->botao_publicado) {
        if (bike_state_set_assistencia_solicitada(c->botao) == ESP_OK) {
            c->botao_publicado = c->botao;
        } else {
            stat_inc(&s_stats.falhas);
        }
    }
}

/**
 * @brief Lê a temperatura pelo leitor configurado e atualiza a validade da leitura.
 *
 * Em sucesso: guarda o valor, marca a leitura válida, zera as falhas
 * consecutivas e publica no bike_state. Em falha: incrementa as falhas
 * consecutivas (saturando em `UINT8_MAX`) e, ao atingir
 * `ASSIST_TEMP_FALHAS_MAX` (3), marca a leitura inválida (sensor com
 * defeito); falhas isoladas mantêm o último valor válido. A falha de
 * leitura não incrementa `s_stats.falhas`.
 *
 * @param c Contexto da task (local a `task_assistencia`).
 *
 * @par Contexto de execução
 * Task `task_assistencia`, a cada `s_temp_periodo_ms` (1000 ms com o
 * padrão). Bloqueia durante a leitura do ADC e no mutex do bike_state (até
 * 20 ms).
 *
 * @par Recursos compartilhados
 * - ADC1 (via `sensors_temperatura_ler`) ou leitor injetado
 *   (`s_cfg.leitor_temperatura`).
 * - mutex do bike_state: tomado em `bike_state_set_temperatura`.
 * - `s_stats.falhas` via `stat_inc` (falha de gravação no bike_state).
 *
 * @par Chamada por
 * task_assistencia.c: `task_assistencia` (contexto: task).
 */
static void amostrar_temperatura(ctx_t *c) {
    float t = 0.0f;
    const esp_err_t r = (s_cfg.leitor_temperatura != NULL)
                            ? s_cfg.leitor_temperatura(&t)
                            : sensors_temperatura_ler(&t);
    if (r == ESP_OK) {
        c->temp_c = t;
        c->temp_valida = true;
        c->falhas_temp = 0;
        if (bike_state_set_temperatura(t) != ESP_OK) {
            stat_inc(&s_stats.falhas);
        }
    } else {
        if (c->falhas_temp < UINT8_MAX) { c->falhas_temp++; }
        if (c->falhas_temp >= ASSIST_TEMP_FALHAS_MAX) {
            c->temp_valida = false;         /* falha persistente: sensor com defeito */
        }
    }
}

/**
 * @brief Executa uma avaliação: lê o estado, decide, comanda motor e alerta e publica.
 *
 * Ordem de operações: (1) snapshot do bike_state; em falha, conta e segue
 * com `estado_valido` = false (regra 1); (2) monta as entradas e chama
 * `assistencia_decidir`; (3) lê o duty real do motor (fonte da verdade);
 * em falha, conta e retorna sem comandar; (4) calcula o novo duty: 0 em
 * `ASSIST_MODO_CORTE`; um passo de `actuators_rampa_proximo_passo` em
 * `ASSIST_MODO_RAMPA` somente se `passo_de_rampa` (passo de subida se o
 * alvo for maior, de descida caso contrário); inalterado nos demais
 * casos; (5) comanda o motor se o duty mudou (em falha, nova tentativa no
 * ciclo seguinte); (6) comanda o alerta se mudou; (7) publica
 * `assistencia_ativa` e o duty no bike_state se mudaram; (8) registra log
 * quando o motivo muda.
 *
 * @param c              Contexto da task (local a `task_assistencia`).
 * @param p              Parâmetros das regras (somente leitura).
 * @param passo_de_rampa true somente nos ciclos periódicos: a rampa tem
 *                       taxa por tempo (passo por ciclo de 50 ms); nos
 *                       despertares por evento apenas os cortes atuam.
 *
 * @par Contexto de execução
 * Task `task_assistencia`. Bloqueia no mutex do bike_state (até 20 ms por
 * chamada) e nas chamadas ao actuators.
 *
 * @par Recursos compartilhados
 * - mutex do bike_state: tomado em `bike_state_snapshot` e
 *   `bike_state_set_assistencia`, um de cada vez; nenhum outro mutex é
 *   mantido ao mesmo tempo.
 * - motor e alerta (actuators): comandados somente por este módulo.
 * - `s_stats.falhas` via `stat_inc`.
 *
 * @par Efeitos colaterais
 * PWM do motor; GPIO do alerta; `ESP_LOGI` na mudança de motivo;
 * `ESP_LOGE` em falha de comando do motor.
 *
 * @par Chamada por
 * task_assistencia.c: `task_assistencia` (contexto: task), no despertar por
 * evento (`passo_de_rampa` = false) e no ciclo periódico (true).
 */
static void avaliar(ctx_t *c, const assist_params_t *p, bool passo_de_rampa) {
    estado_bicicleta_t est = {0};
    const bool ok = (bike_state_snapshot(&est) == ESP_OK);
    if (!ok) { stat_inc(&s_stats.falhas); }

    const assist_entrada_t in = {
        .estado_valido = ok, .botao = c->botao,
        .freio = est.freio_acionado, .inclinada = est.inclinada, .carregador = est.carregador_ligado,
        .velocidade_kmh = est.velocidade_kmh,
        .temp_valida = c->temp_valida, .temp_c = c->temp_c,
    };
    const assist_saida_t s = assistencia_decidir(&in, &c->mem, p);

    /* O duty real do motor é a fonte da verdade (não uma cópia local). */
    uint8_t atual = 0;
    if (actuators_motor_get_duty_pct(&atual) != ESP_OK) {
        stat_inc(&s_stats.falhas);
        return;
    }

    uint8_t novo = atual;
    if (s.modo == ASSIST_MODO_CORTE) {
        novo = 0;                                    /* sem rampa */
    } else if (passo_de_rampa) {
        const uint8_t passo = (s.duty_alvo_pct > atual) ? p->passo_subida_pct : p->passo_descida_pct;
        novo = actuators_rampa_proximo_passo(atual, s.duty_alvo_pct, passo);   /* função pura do actuators */
    }
    if (novo != atual) {
        if (actuators_motor_set_duty_pct(novo) == ESP_OK) {
            atual = novo;
        } else {
            stat_inc(&s_stats.falhas);
            ESP_LOGE(TAG, "falha ao comandar o motor para %u%% (tentara de novo no proximo ciclo)", (unsigned)novo);
        }
    }

    if (s.alerta != c->alerta) {
        if (actuators_alerta_set(s.alerta) == ESP_OK) { c->alerta = s.alerta; }
        else { stat_inc(&s_stats.falhas); }
    }

    if (atual != c->duty_publicado) {
        if (bike_state_set_assistencia(atual > 0U, atual) == ESP_OK) { c->duty_publicado = atual; }
        else { stat_inc(&s_stats.falhas); }
    }

    if (s.motivo != c->motivo_anterior) {
        c->motivo_anterior = s.motivo;
        ESP_LOGI(TAG, "%s (motor %u%%)", assistencia_motivo_str(s.motivo), (unsigned)atual);
    }
}

/* ============================================================================
 *  A task
 * ========================================================================== */

/**
 * @brief Corpo da Task Assistência: espera evento com prazo, reavalia a segurança e executa o ciclo periódico.
 *
 * Inicialização: período em ticks, ciclos por leitura de temperatura
 * (`s_temp_periodo_ms` / `s_periodo_ms`, 20 com o padrão), parâmetros do
 * Kconfig, memória de partida (rearme pendente), filtro do botão em
 * "solto" e o instante do primeiro ciclo (agora + um período).
 *
 * A cada iteração: (1) calcula o tempo restante até o próximo ciclo
 * (subtração modular, válida mesmo com o contador de ticks dando a volta);
 * se ainda não venceu, bloqueia em `xQueueReceive` na fila de eventos por
 * esse tempo; (2) verifica o pedido de término; (3) se acordou por evento,
 * conta o evento e chama `avaliar` sem passo de rampa, sem alterar o
 * relógio periódico; (4) caso contrário, executa o ciclo periódico:
 * avança o instante do próximo ciclo em um período (sem erro acumulado),
 * contabiliza o ciclo e o atraso, esvazia as filas, amostra o botão, lê a
 * temperatura a cada N ciclos (incluindo o primeiro) e chama `avaliar`
 * com passo de rampa.
 *
 * Na saída: motor a 0 %, alerta desligado, `assistencia_ativa` = false com
 * duty 0 e `assistencia_solicitada` = false no bike_state (falha para o
 * lado seguro; erros ignorados); em seguida dá `s_sem_fim` e exclui a si
 * mesma.
 *
 * @param arg Não utilizado (NULL).
 *
 * @par Contexto de execução
 * Task `task_assistencia`, prioridade `PRIO_ASSISTENCIA` (3). Bloqueia na
 * fila de eventos (até um período), no mutex do bike_state e nas chamadas
 * ao actuators e ao ADC.
 *
 * @par Recursos compartilhados
 * - fila `s_cfg.fila_eventos`: produtores Task Freio e Task Inclinação;
 *   consumidor esta task.
 * - fila `s_cfg.fila_botao` (via `esvaziar_filas`).
 * - mutex do bike_state, motor e alerta (via `avaliar` e na saída).
 * - `s_stats` (`s_mux`): `ciclos` e `ciclos_atrasados` atualizados
 *   diretamente na seção crítica; demais via `stat_inc`.
 * - `s_parar`; `s_sem_fim`.
 *
 * @par Chamada por
 * Kernel do FreeRTOS, a partir de `xTaskCreateStatic` em
 * `task_assistencia_start`.
 */
static void task_assistencia(void *arg) {
    (void)arg;
    const TickType_t periodo_ticks = pdMS_TO_TICKS(s_periodo_ms);
    const uint32_t ciclos_por_temp = s_temp_periodo_ms / s_periodo_ms;
    const assist_params_t params = assistencia_params_padrao();

    ctx_t ctx = {0};
    assistencia_memoria_init(&ctx.mem);
    sensors_debounce_init(&ctx.filtro_botao, false);
    ctx.motivo_anterior = ASSIST_MOTIVO_NENHUM;

    uint32_t n = 0;
    /* Instante do próximo ciclo periódico: avança de período em período a
     * partir do início, sem acumular erro (mesmo princípio do
     * xTaskDelayUntil). */
    TickType_t proximo = xTaskGetTickCount() + periodo_ticks;

    for (;;) {
        /* Espera na fila com prazo: bloqueia até chegar um evento ou até o
         * próximo ciclo periódico. Um evento (freio, inclinação) desperta a
         * task imediatamente, sem aguardar os 50 ms. A subtração é modular:
         * permanece correta quando o contador de ticks dá a volta. */
        const TickType_t agora = xTaskGetTickCount();
        const TickType_t restante = proximo - agora;
        const bool atrasado = ((int32_t)restante <= 0);

        bool por_evento = false;
        if (!atrasado) {
            evento_t ev;
            por_evento = (xQueueReceive(s_cfg.fila_eventos, &ev, restante) == pdTRUE);
        }
        if (parar_solicitado()) {
            break;
        }

        if (por_evento) {
            /* Despertar antecipado: reavalia a segurança (cortes), sem
             * avançar a rampa e sem alterar o relógio periódico. */
            stat_inc(&s_stats.eventos_recebidos);
            avaliar(&ctx, &params, false);
            continue;
        }

        /* --- Ciclo periódico --- */
        proximo += periodo_ticks;
        portENTER_CRITICAL(&s_mux);
        s_stats.ciclos++;
        if (atrasado) { s_stats.ciclos_atrasados++; }
        portEXIT_CRITICAL(&s_mux);

        esvaziar_filas();
        amostrar_botao(&ctx);
        if ((n % ciclos_por_temp) == 0U) {
            amostrar_temperatura(&ctx);
        }
        n++;
        avaliar(&ctx, &params, true);
    }

    /* Na saída, tudo no estado seguro (falha para o lado seguro). */
    (void)actuators_motor_set_duty_pct(0);
    (void)actuators_alerta_set(false);
    (void)bike_state_set_assistencia(false, 0);
    (void)bike_state_set_assistencia_solicitada(false);

    xSemaphoreGive(s_sem_fim);
    vTaskDelete(NULL);
}

/* ============================================================================
 *  API
 * ========================================================================== */

/**
 * @brief Valida a configuração, leva motor e alerta ao estado seguro e cria a Task Assistência.
 *
 * Ordem de operações: (1) valida `cfg`, as filas e os períodos (0 seleciona
 * o padrão; ciclo >= `ASSIST_PERIODO_MIN_MS` = 20 ms e múltiplo do tique;
 * período da temperatura >= ciclo e múltiplo dele); (2) sob `s_mux`,
 * recusa se `s_rodando` e, caso contrário, reserva, limpa `s_parar` e zera
 * `s_stats`; (3) comanda o motor a 0 %: em falha (por exemplo, actuators
 * não inicializado), desfaz a reserva, registra erro e retorna sem criar a
 * task; (4) desliga o alerta (erro ignorado); (5) copia `cfg` e os
 * períodos; (6) cria `s_sem_fim` na primeira chamada e o esvazia; (7) cria
 * a task e publica o handle sob `s_mux`.
 *
 * @param cfg Configuração (pertence ao chamador; copiada para `s_cfg`).
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_ARG se `cfg`, `fila_eventos`
 *         ou `fila_botao` for NULL ou se os períodos forem inválidos;
 *         ESP_ERR_INVALID_STATE se a task já estiver em execução; o erro
 *         devolvido por `actuators_motor_set_duty_pct` no passo (3).
 *
 * @par Contexto de execução
 * Qualquer task (em produção, `app_main`). Bloqueia apenas nas chamadas ao
 * actuators. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): `s_rodando`, `s_parar`, `s_stats`, `s_handle`;
 *   também tomado por `task_assistencia_stop`, `stat_inc`,
 *   `parar_solicitado`, `task_assistencia`, `task_assistencia_stats_obter`
 *   e `task_assistencia_stack_livre_bytes`.
 * - motor e alerta (actuators): comandados aqui antes de a task existir;
 *   depois, somente pela task.
 * - `s_cfg`, `s_periodo_ms`, `s_temp_periodo_ms`: escritos sem trava,
 *   antes de a task existir.
 * - `s_sem_fim`: criado (uma vez) e esvaziado.
 *
 * @par Efeitos colaterais
 * PWM do motor a 0 %; alerta desligado; cria a task; `ESP_LOGI` com
 * prioridade e períodos; `ESP_LOGW` em `start` duplicado; `ESP_LOGE` se o
 * estado seguro não puder ser aplicado.
 *
 * @par Chamada por
 * main.c: `app_main` (contexto: task principal). Testes:
 * test_task_assistencia.c (grupos `[hw]` e `[integ]`).
 */
esp_err_t task_assistencia_start(const task_assistencia_cfg_t *cfg) {
    if (cfg == NULL || cfg->fila_eventos == NULL || cfg->fila_botao == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint32_t periodo = (cfg->periodo_ms == 0U) ? ASSIST_PERIODO_MS : cfg->periodo_ms;
    const uint32_t temp_periodo = (cfg->temp_periodo_ms == 0U) ? ASSIST_TEMP_PERIODO_MS : cfg->temp_periodo_ms;
    if (periodo < ASSIST_PERIODO_MIN_MS || (periodo % portTICK_PERIOD_MS) != 0U ||
        temp_periodo < periodo || (temp_periodo % periodo) != 0U) {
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
    s_stats   = (task_assistencia_stats_t){0};
    portEXIT_CRITICAL(&s_mux);

    /* Estado seguro antes de a task existir: o motor começa parado, e um
     * actuators não inicializado impede o start (em vez de o problema ser
     * descoberto pela task). */
    const esp_err_t seguro = actuators_motor_set_duty_pct(0);
    if (seguro != ESP_OK) {
        portENTER_CRITICAL(&s_mux);
        s_rodando = false;
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGE(TAG, "nao foi possivel levar o motor ao estado seguro: %s", esp_err_to_name(seguro));
        return seguro;
    }
    (void)actuators_alerta_set(false);

    s_cfg             = *cfg;
    s_periodo_ms      = periodo;
    s_temp_periodo_ms = temp_periodo;
    if (s_sem_fim == NULL) {
        s_sem_fim = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    }
    (void)xSemaphoreTake(s_sem_fim, 0);

    const TaskHandle_t h = xTaskCreateStatic(task_assistencia, "task_assistencia",
                                             sizeof(s_stack) / sizeof(s_stack[0]),
                                             NULL, PRIO_ASSISTENCIA, s_stack, &s_tcb);
    portENTER_CRITICAL(&s_mux);
    s_handle = h;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "iniciada (prio %d, ciclo %u ms, temperatura a cada %u ms)",
             PRIO_ASSISTENCIA, (unsigned)periodo, (unsigned)temp_periodo);
    return ESP_OK;
}

/**
 * @brief Solicita o término da Task Assistência e aguarda a confirmação.
 *
 * Ordem de operações: (1) sob `s_mux`, recusa se a task não estiver em
 * execução e marca `s_parar`; (2) aguarda `s_sem_fim` por até
 * 3 x `s_periodo_ms` + 200 ms (350 ms com o período padrão); antes de dar
 * o semáforo, a task leva motor e alerta ao estado seguro; (3) aguarda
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
 *   `task_assistencia`.
 *
 * @par Efeitos colaterais
 * `ESP_LOGE` se a task não terminar no prazo.
 *
 * @par Chamada por
 * Testes: test_fixture.c (`fixture_desmontar_tudo`) e
 * test_task_assistencia.c. Não é chamada pelo firmware de produção.
 */
esp_err_t task_assistencia_stop(void) {
    portENTER_CRITICAL(&s_mux);
    if (!s_rodando) {
        portEXIT_CRITICAL(&s_mux);
        return ESP_ERR_INVALID_STATE;
    }
    s_parar = true;
    portEXIT_CRITICAL(&s_mux);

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
 * - `s_mux` (`portMUX`): a cópia de `s_stats` ocorre inteira sob a trava.
 *
 * @par Chamada por
 * main.c: `imprimir_diagnostico` (contexto: task principal). Testes:
 * test_task_assistencia.c.
 */
esp_err_t task_assistencia_stats_obter(task_assistencia_stats_t *stats) {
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
 * test_task_assistencia.c.
 */
uint32_t task_assistencia_stack_livre_bytes(void) {
    portENTER_CRITICAL(&s_mux);
    const TaskHandle_t h = s_handle;
    portEXIT_CRITICAL(&s_mux);
    return (h == NULL) ? 0U : (uint32_t)uxTaskGetStackHighWaterMark(h);
}
