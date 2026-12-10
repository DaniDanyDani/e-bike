/*
 * tasks_amostras.h - Amostra de telemetria enviada pela Task Roda.
 * A Task Telemetria (módulo futuro) consome esta fila.
 */
#pragma once

#include <stdint.h>

typedef struct {
    int64_t  t_us;            /* esp_timer_get_time() na coleta           */
    float    velocidade_kmh;  /* velocidade filtrada (janela móvel)        */
    uint32_t pulsos_total;    /* pulsos aceitos desde o start (odômetro)   */
    uint32_t intervalo_ms;    /* intervalo REAL desde a coleta anterior    */
} amostra_roda_t;

/* A fila DEVE ser criada com este tamanho de item. */
#define AMOSTRA_RODA_ITEM_SIZE   (sizeof(amostra_roda_t))