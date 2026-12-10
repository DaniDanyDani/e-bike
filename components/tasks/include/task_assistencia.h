/*
 * ============================================================================
 *  task_assistencia.h  -  Task Assistência (prioridade 3)
 * ============================================================================
 *  PAPEL: único dono do MOTOR. A cada ciclo aplica as regras de
 *  intertravamento (tabela aprovada) ao estado da bicicleta e comanda o PWM
 *  do motor e o alerta.
 *
 *  COM QUEM SE COMUNICA
 *   Entradas : fila_eventos (evento_t: Freio e Inclinação, só para ACORDAR),
 *              fila_botao (sensors_evt_t, esvaziada), bike_state (níveis),
 *              leitor de temperatura (injetável).
 *   Saídas   : actuators (motor, alerta) e bike_state.
 *
 *  TABELA DE REGRAS (prioridade decrescente)
 *   1 estado indisponível -> corta          6 temperatura inválida -> corta + alerta
 *   2 freio               -> corta          7 rearme pendente      -> corta
 *   3 inclinação          -> corta (+alerta se botão apertado)
 *   4 carregador ligado   -> corta          8 velocidade alta      -> rampa até 0
 *   5 temperatura alta    -> corta + alerta 9 botão apertado       -> rampa até o alvo
 *                                           10 botão solto         -> rampa até 0
 *  "Corta" = 0 imediato, sem rampa. Toda condição 1-6 exige soltar e apertar
 *  o botão de novo depois (rearme).
 * ============================================================================
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifdef CONFIG_BIKE_TEMP_PROTECAO
#define ASSIST_PROTECAO_TERMICA   true
#else
#define ASSIST_PROTECAO_TERMICA   false
#endif

/* ----------------------------- lógica PURA ---------------------------------- */

typedef struct {
    uint8_t duty_alvo_pct;
    uint8_t passo_subida_pct;
    uint8_t passo_descida_pct;
    float   vel_limite_kmh;
    float   vel_histerese_kmh;
    bool    protecao_termica;
    float   temp_limite_c;
    float   temp_retomada_c;
} assist_params_t;

typedef struct {
    bool  estado_valido;     /* o snapshot do bike_state foi obtido?         */
    bool  botao;             /* botão do guidão (já filtrado)                */
    bool  freio;
    bool  inclinada;
    bool  carregador;
    float velocidade_kmh;
    bool  temp_valida;       /* há leitura de temperatura confiável?         */
    float temp_c;
} assist_entrada_t;

/** Memória entre ciclos (pertence à task chamadora; sem globais). */
typedef struct {
    bool rearme_pendente;    /* exige soltar o botão antes de assistir       */
    bool termico_bloqueado;  /* histerese da temperatura                     */
    bool vel_bloqueada;      /* histerese da velocidade                      */
} assist_memoria_t;

typedef enum {
    ASSIST_MODO_CORTE = 0,   /* motor a 0 AGORA, sem rampa                   */
    ASSIST_MODO_RAMPA,       /* aproxima o duty do alvo pela rampa           */
} assist_modo_t;

typedef enum {
    ASSIST_MOTIVO_NENHUM = 0,            /* só estado inicial; nunca é devolvido */
    ASSIST_MOTIVO_ESTADO_INDISPONIVEL,
    ASSIST_MOTIVO_FREIO,
    ASSIST_MOTIVO_INCLINACAO,
    ASSIST_MOTIVO_CARREGADOR,
    ASSIST_MOTIVO_TEMPERATURA,
    ASSIST_MOTIVO_TEMP_INVALIDA,
    ASSIST_MOTIVO_REARME,
    ASSIST_MOTIVO_VELOCIDADE,
    ASSIST_MOTIVO_ASSISTINDO,
    ASSIST_MOTIVO_BOTAO_SOLTO,
    ASSIST_MOTIVO_TOTAL,                 /* sentinela: número de motivos       */
} assist_motivo_t;

typedef struct {
    uint8_t         duty_alvo_pct;
    assist_modo_t   modo;
    bool            alerta;
    assist_motivo_t motivo;
} assist_saida_t;

assist_params_t assistencia_params_padrao(void);
/** Memória de partida: rearme PENDENTE (o botão precisa ser solto após o boot). */
void            assistencia_memoria_init(assist_memoria_t *m);
/** Aplica a tabela de regras. Atualiza a memória (histereses e rearme).
 *  Ponteiro NULL = corta (falha para o lado seguro). */
assist_saida_t  assistencia_decidir(const assist_entrada_t *e, assist_memoria_t *m, const assist_params_t *p);
const char     *assistencia_motivo_str(assist_motivo_t motivo);

/* -------------------------------- a task ----------------------------------- */

typedef struct {
    QueueHandle_t fila_eventos;   /* itens de EVENTO_ITEM_SIZE                */
    QueueHandle_t fila_botao;     /* itens de SENSORS_EVT_ITEM_SIZE           */
    uint32_t      periodo_ms;     /* 0 = ASSIST_PERIODO_MS; múltiplo do tick  */
    /* Leitor de temperatura. NULL = sensors_temperatura_ler (o real). Testes
     * injetam um leitor falso (injeção de dependência). */
    esp_err_t   (*leitor_temperatura)(float *celsius);
    uint32_t      temp_periodo_ms; /* 0 = ASSIST_TEMP_PERIODO_MS; múltiplo de periodo_ms */
} task_assistencia_cfg_t;

typedef struct {
    uint32_t ciclos;              /* ciclos periódicos                         */
    uint32_t ciclos_atrasados;    /* ciclo começou depois do instante previsto */
    uint32_t eventos_recebidos;   /* eventos de Freio/Inclinação consumidos    */
    uint32_t eventos_botao;       /* eventos da ISR do botão esvaziados        */
    uint32_t falhas;              /* erros de estado/atuador/sensor            */
} task_assistencia_stats_t;

/** Leva motor e alerta ao estado seguro e cria a task. Falha (sem criar a
 *  task) se o actuators não estiver inicializado. */
esp_err_t task_assistencia_start(const task_assistencia_cfg_t *cfg);
/** Pede o término; a task deixa motor e alerta desligados ao sair. */
esp_err_t task_assistencia_stop(void);
esp_err_t task_assistencia_stats_obter(task_assistencia_stats_t *stats);
uint32_t  task_assistencia_stack_livre_bytes(void);

#ifdef __cplusplus
}
#endif