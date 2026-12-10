/*
 * ============================================================================
 *  tasks_amostras.h  -  Amostra de velocidade enviada pela Task Roda à Task
 *                       Telemetria
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Define o item da fila (*queue*) de telemetria, pela qual a Task Roda
 *    entrega a cada ciclo uma amostra de velocidade, consumida e agregada
 *    pela Task Telemetria.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhum: apenas um tipo e uma macro.
 *
 *  RECURSOS COMPARTILHADOS
 *  +----------------+-------------------+------------------------------+---------------------------------+--------------------------+
 *  | Recurso        | Tipo              | Quem escreve (produtor)      | Quem lê (consumidor)            | Proteção                 |
 *  +----------------+-------------------+------------------------------+---------------------------------+--------------------------+
 *  | fila de        | `QueueHandle_t`   | Task Roda (`task_roda`,      | Task Telemetria                 | primitiva do FreeRTOS    |
 *  | telemetria     | de                | `xQueueSend` com timeout 0)  | (`task_telemetria`,             | (cópia do item na fila)  |
 *  |                | `amostra_roda_t`  |                              | `xQueueReceive` com timeout 0)  |                          |
 *  +----------------+-------------------+------------------------------+---------------------------------+--------------------------+
 *    A fila é criada por `main.c: app_main` (estática, `FILA_TELEMETRIA_LEN`
 *    itens) ou por `test_fixture.c: setUp`.
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Incluído por task_roda.c, task_telemetria.h, task_telemetria.c,
 *    main.c e pelos testes do componente.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    Nenhuma: o tipo é copiado por valor.
 * ============================================================================
 */
#pragma once

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * Amostra produzida pela Task Roda a cada coleta aceita.
 *   `t_us`          : `esp_timer_get_time()` na coleta, em us.
 *   `velocidade_kmh`: velocidade filtrada pela janela móvel, em km/h (o
 *                     último valor plausível).
 *   `pulsos_total`  : pulsos aceitos desde o início da task (odômetro).
 *   `intervalo_ms`  : intervalo real desde a coleta anterior, em ms; usado
 *                     como peso na média da Telemetria.
 * ------------------------------------------------------------------------- */
typedef struct {
    int64_t  t_us;            /* esp_timer_get_time() na coleta (us)       */
    float    velocidade_kmh;  /* velocidade filtrada (janela móvel), km/h  */
    uint32_t pulsos_total;    /* pulsos aceitos desde o start (odômetro)   */
    uint32_t intervalo_ms;    /* intervalo real desde a coleta anterior    */
} amostra_roda_t;

/* Tamanho do item, em bytes. A fila de telemetria deve ser criada com este
 * tamanho de item. */
#define AMOSTRA_RODA_ITEM_SIZE   (sizeof(amostra_roda_t))
