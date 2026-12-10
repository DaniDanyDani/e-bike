/*
 * ============================================================================
 *  task_assistencia.c  -  Regras de intertravamento + Task Assistência
 * ============================================================================
 *  ESTRUTURA
 *   1. Lógica PURA: assistencia_decidir (a tabela de regras).
 *   2. A task: laço de "espera na fila com prazo" + ciclo periódico.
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

/* Níveis de log: LOGI = mudança do MOTIVO da decisão (raro, é a história do
 * que o motor fez); LOGE = falha ao comandar atuador ou ler estado (o que
 * pode deixar o motor ligado indevidamente). Nada loga a cada ciclo. */
static const char *TAG = "task_assistencia";

_Static_assert((ASSIST_PERIODO_MS % portTICK_PERIOD_MS) == 0U, "periodo deve ser multiplo do tick");
_Static_assert((ASSIST_TEMP_PERIODO_MS % ASSIST_PERIODO_MS) == 0U, "periodo da temperatura deve ser multiplo do periodo");
_Static_assert(CONFIG_BIKE_TEMP_RETOMADA_C < CONFIG_BIKE_TEMP_LIMITE_C, "retomada deve ser menor que o limite (histerese)");
_Static_assert(ASSIST_PERIODO_MIN_MS > portTICK_PERIOD_MS, "o minimo deve ser maior que 1 tick; senao 'abaixo do minimo' vira 0, que significa padrao");

/* ============================================================================
 *  Lógica PURA
 * ========================================================================== */

assist_params_t assistencia_params_padrao(void)
{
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

void assistencia_memoria_init(assist_memoria_t *m)
{
    if (m == NULL) { return; }
    m->rearme_pendente   = true;    /* botão apertado no boot NÃO liga o motor */
    m->termico_bloqueado = false;
    m->vel_bloqueada     = false;
}

/* Todo bloqueio das regras 1-6: corta e marca o rearme. */
static assist_saida_t bloqueio(assist_memoria_t *m, assist_motivo_t motivo, bool alerta)
{
    m->rearme_pendente = true;
    return (assist_saida_t){ .duty_alvo_pct = 0, .modo = ASSIST_MODO_CORTE,
                             .alerta = alerta, .motivo = motivo };
}

assist_saida_t assistencia_decidir(const assist_entrada_t *e, assist_memoria_t *m, const assist_params_t *p)
{
    /* Qualquer ponteiro nulo é bug do chamador: falha para o lado seguro. */
    if (e == NULL || m == NULL || p == NULL) {
        return (assist_saida_t){ .duty_alvo_pct = 0, .modo = ASSIST_MODO_CORTE,
                                 .alerta = false, .motivo = ASSIST_MOTIVO_ESTADO_INDISPONIVEL };
    }

    /* --- Histereses (atualizadas ANTES das regras) ----------------------- */

    /* Temperatura NaN conta como inválida (qualquer comparação com NaN é falsa). */
    const bool temp_ok = e->temp_valida && !isnan(e->temp_c);
    if (!p->protecao_termica) {
        m->termico_bloqueado = false;
    } else if (temp_ok) {
        if (e->temp_c >= p->temp_limite_c) {
            m->termico_bloqueado = true;
        } else if (e->temp_c <= p->temp_retomada_c) {
            m->termico_bloqueado = false;          /* entre os dois: MANTÉM */
        }
    }

    /* "!(v < limite)" também pega NaN: velocidade inválida bloqueia. */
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
     * Depois de um bloqueio (ou do boot), soltar o botão é obrigatório. Sem
     * isto, a condição de bloqueio sumir com o dedo no botão faria o motor
     * "disparar sozinho". */
    if (m->rearme_pendente) {
        if (!e->botao) {
            m->rearme_pendente = false;            /* soltou: rearmado */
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

const char *assistencia_motivo_str(assist_motivo_t motivo)
{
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
 *  Estado da task (alocação ESTÁTICA, como as outras)
 * ========================================================================== */

static StaticTask_t s_tcb;
static StackType_t  s_stack[STACK_ASSISTENCIA_BYTES] __attribute__((aligned(portBYTE_ALIGNMENT)));
static StaticSemaphore_t s_sem_buf;
static SemaphoreHandle_t s_sem_fim = NULL;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool                     s_rodando = false;
static bool                     s_parar   = false;
static TaskHandle_t             s_handle  = NULL;
static task_assistencia_stats_t s_stats;
static task_assistencia_cfg_t   s_cfg;
static uint32_t                 s_periodo_ms      = ASSIST_PERIODO_MS;
static uint32_t                 s_temp_periodo_ms = ASSIST_TEMP_PERIODO_MS;

static void stat_inc(uint32_t *campo)
{
    portENTER_CRITICAL(&s_mux);
    (*campo)++;
    portEXIT_CRITICAL(&s_mux);
}

static bool parar_solicitado(void)
{
    portENTER_CRITICAL(&s_mux);
    const bool p = s_parar;
    portEXIT_CRITICAL(&s_mux);
    return p;
}

/* Contexto local da task: ninguém mais o enxerga (sem globais). */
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

/* Esvazia filas SEM bloquear, só para contar (e para não encherem). */
static void esvaziar_filas(void)
{
    evento_t ev;
    while (xQueueReceive(s_cfg.fila_eventos, &ev, 0) == pdTRUE) {
        stat_inc(&s_stats.eventos_recebidos);
    }
    sensors_evt_t eb;
    while (xQueueReceive(s_cfg.fila_botao, &eb, 0) == pdTRUE) {
        stat_inc(&s_stats.eventos_botao);
    }
}

static void amostrar_botao(ctx_t *c)
{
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

static void amostrar_temperatura(ctx_t *c)
{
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

/* Uma avaliação: lê, decide, comanda. passo_de_rampa = só nos ciclos
 * periódicos (a rampa tem taxa POR TEMPO). */
static void avaliar(ctx_t *c, const assist_params_t *p, bool passo_de_rampa)
{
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

    /* O duty REAL do motor é a verdade (não uma cópia local). */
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
 *  A TASK
 * ========================================================================== */

static void task_assistencia(void *arg)
{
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
     * partir do início, então NÃO acumula erro (mesma ideia do xTaskDelayUntil). */
    TickType_t proximo = xTaskGetTickCount() + periodo_ticks;

    for (;;) {
        /* ESPERA NA FILA COM PRAZO: bloqueia até chegar evento OU até o
         * próximo ciclo periódico. Evento (freio, inclinação) acorda a task
         * na hora, sem esperar os 50 ms. A subtração é modular: funciona
         * mesmo quando o contador de ticks dá a volta. */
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
            /* Acordou antes do prazo: reavalia a SEGURANÇA (cortes), sem
             * avançar a rampa e sem mexer no relógio periódico. */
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

    /* Ao sair, deixa tudo no estado seguro (falhar para o lado seguro). */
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

esp_err_t task_assistencia_start(const task_assistencia_cfg_t *cfg)
{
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

    /* Estado seguro ANTES de a task existir: assim o motor começa parado e
     * um actuators não inicializado impede o start (em vez de a task
     * descobrir o problema sozinha). */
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

esp_err_t task_assistencia_stop(void)
{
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
    vTaskDelay(MS_PARA_TICKS_CEIL(30U));   /* a IDLE limpa o TCB antes de reusarmos */

    portENTER_CRITICAL(&s_mux);
    s_rodando = false;
    s_handle  = NULL;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

esp_err_t task_assistencia_stats_obter(task_assistencia_stats_t *stats)
{
    if (stats == NULL) { return ESP_ERR_INVALID_ARG; }
    portENTER_CRITICAL(&s_mux);
    *stats = s_stats;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

uint32_t task_assistencia_stack_livre_bytes(void)
{
    portENTER_CRITICAL(&s_mux);
    const TaskHandle_t h = s_handle;
    portEXIT_CRITICAL(&s_mux);
    return (h == NULL) ? 0U : (uint32_t)uxTaskGetStackHighWaterMark(h);
}