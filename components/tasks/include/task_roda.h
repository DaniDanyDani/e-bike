/*
 * ============================================================================
 *  task_roda.h  -  Task Roda (prioridade 3)
 * ============================================================================
 *  PAPEL: a cada RODA_PERIODO_MS, coleta os pulsos do Hall, calcula a
 *  velocidade, grava no bike_state e envia uma amostra à telemetria.
 *
 *  COM QUEM SE COMUNICA
 *   Entrada : contador do Hall (sensors_irq, coleta atômica)
 *   Saída   : bike_state (mutex) e fila_telemetria (amostra_roda_t)
 *
 *  TEMPORIZAÇÃO: xTaskDelayUntil (período FIXO, sem drift). Veja task_roda.c.
 * ============================================================================
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RODA_JANELA_MAX   16U

typedef struct {
    QueueHandle_t fila_telemetria;   /* itens de AMOSTRA_RODA_ITEM_SIZE        */
    uint32_t      periodo_ms;        /* 0 = RODA_PERIODO_MS; múltiplo do tick  */
    void        (*gancho_ciclo)(void); /* SÓ TESTES: chamado a cada ciclo.
                                          Deve ser NULL em produção.           */
} task_roda_cfg_t;

typedef struct {
    uint32_t ciclos;                 /* ciclos iniciados                        */
    uint32_t ciclos_atrasados;       /* xTaskDelayUntil não precisou esperar    */
    uint32_t leituras_implausiveis;  /* amostras descartadas (> máx. plausível) */
    uint32_t amostras_descartadas;   /* fila de telemetria cheia                */
    uint32_t falhas;                 /* erros de sensor/estado                  */
    int64_t  t_primeiro_us;          /* início do 1º ciclo                      */
    int64_t  t_ultimo_us;            /* início do último ciclo                  */
    uint32_t desvio_max_us;          /* maior |período real - período nominal|  */
} task_roda_stats_t;

/** Janela móvel de pulsos e intervalos (estrutura PURA, sem alocação). */
typedef struct {
    uint32_t pulsos[RODA_JANELA_MAX];
    uint32_t intervalo_ms[RODA_JANELA_MAX];
    uint8_t  tamanho;       /* capacidade (1..RODA_JANELA_MAX)  */
    uint8_t  proximo;       /* posição da próxima escrita        */
    uint8_t  preenchidas;   /* quantas posições já têm dado      */
} roda_janela_t;

esp_err_t task_roda_start(const task_roda_cfg_t *cfg);
esp_err_t task_roda_stop(void);
esp_err_t task_roda_stats_obter(task_roda_stats_t *stats);
uint32_t  task_roda_stack_livre_bytes(void);

/* ---------------------------- lógica PURA --------------------------------- */

/** km/h = (pulsos / pulsos_por_volta) * circunferência_mm / intervalo_ms * 3,6.
 *  (mm/ms = m/s; vezes 3,6 = km/h.)  NaN se intervalo = 0, circ <= 0 ou ppv <= 0. */
float roda_velocidade_kmh(uint32_t pulsos, uint32_t intervalo_ms, float circ_mm, float pulsos_por_volta);

/** tamanho é limitado a 1..RODA_JANELA_MAX. */
void  roda_janela_init(roda_janela_t *j, uint8_t tamanho);
/** Ignora amostras com intervalo 0. Sobrescreve a mais antiga quando cheia. */
void  roda_janela_adicionar(roda_janela_t *j, uint32_t pulsos, uint32_t intervalo_ms);
/** Soma de pulsos / soma de intervalos. Janela vazia = 0 (sem dado = parado). */
float roda_janela_velocidade_kmh(const roda_janela_t *j, float circ_mm, float pulsos_por_volta);

/** 0 <= v <= VELOCIDADE_MAX_PLAUSIVEL_KMH. NaN é implausível. */
bool  roda_velocidade_plausivel(float kmh);
/** intervalo_us >= RODA_INTERVALO_MIN_PCT % do período. */
bool  roda_intervalo_valido(int64_t intervalo_us, uint32_t periodo_ms);

#ifdef __cplusplus
}
#endif