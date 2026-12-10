/* test_fixture.h - Montagem/desmontagem comuns a todos os testes do tasks. */
#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_log.h"

extern QueueHandle_t g_q_isr_freio;   /* ISR do freio  -> Task Freio       */
extern QueueHandle_t g_q_isr_botao;   /* ISR do botão  -> (Assistência)    */
extern QueueHandle_t g_q_eventos;     /* Task Freio    -> Assistência      */
extern QueueHandle_t g_q_telemetria;  /* Task Roda     -> Telemetria       */

void fixture_silenciar_modulos(esp_log_level_t nivel);
void fixture_desmontar_tudo(void);