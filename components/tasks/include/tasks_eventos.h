/*
 * tasks_eventos.h - Evento enviado pelas tasks de sensores à Task Assistência.
 * Já define os tipos de TODAS as tasks para a Assistência ter um único
 * ponto de leitura; por ora só o Freio os produz.
 */
#pragma once

#include <stdint.h>

typedef enum {
    EVT_FREIO_ACIONADO = 0,
    EVT_FREIO_SOLTO,
    EVT_ASSIST_BOTAO,          /* produzido pela Assistência/botão (módulo futuro) */
    EVT_INCLINACAO_PERIGOSA,   /* Task Inclinação (módulo futuro) */
    EVT_INCLINACAO_NORMAL,
} evento_tipo_t;

typedef struct {
    evento_tipo_t tipo;
    int64_t       t_us;        /* esp_timer_get_time() no momento do envio */
} evento_t;

/* A fila de eventos DEVE ser criada com este tamanho de item. */
#define EVENTO_ITEM_SIZE   (sizeof(evento_t))