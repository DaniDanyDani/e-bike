/*
 * ============================================================================
 *  tasks_eventos.h  -  Tipo do evento enviado à Task Assistência
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Define o item da fila (*queue*) de eventos, único canal pelo qual as
 *    tasks de sensores avisam a Task Assistência de uma mudança relevante.
 *    O enumerado reúne os tipos de todas as tasks, para que a Assistência
 *    tenha um único ponto de leitura.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhum: apenas tipos e uma macro.
 *
 *  RECURSOS COMPARTILHADOS
 *  +----------------+-----------------+--------------------------------+-------------------------------+--------------------------+
 *  | Recurso        | Tipo            | Quem escreve (produtor)        | Quem lê (consumidor)          | Proteção                 |
 *  +----------------+-----------------+--------------------------------+-------------------------------+--------------------------+
 *  | fila de        | `QueueHandle_t` | Task Freio (`EVT_FREIO_*`),    | Task Assistência              | primitiva do FreeRTOS    |
 *  | eventos        | de `evento_t`   | Task Inclinação                | (`task_assistencia`,          | (cópia do item na fila)  |
 *  |                |                 | (`EVT_INCLINACAO_*`)           | `esvaziar_filas`)             |                          |
 *  +----------------+-----------------+--------------------------------+-------------------------------+--------------------------+
 *    A fila é criada por `main.c: app_main` (estática, `FILA_EVENTOS_LEN`
 *    itens) ou por `test_fixture.c: setUp`.
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Incluído por task_freio.c, task_inclinacao.c, task_assistencia.c,
 *    task_inclinacao.h, main.c e pelos testes do componente.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    A Assistência usa o evento apenas para despertar antes do fim do ciclo;
 *    o conteúdo (`tipo`, `t_us`) não é interpretado por ela: os níveis
 *    atuais são relidos do bike_state.
 * ============================================================================
 */
#pragma once

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * Tipo do evento.
 *   `EVT_FREIO_ACIONADO`, `EVT_FREIO_SOLTO`: produzidos pela Task Freio
 *       (`task_freio.c: avaliar`) na transição do freio.
 *   `EVT_ASSIST_BOTAO`: reservado; nenhum módulo o produz (o botão chega à
 *       Assistência pela fila própria da ISR do botão).
 *   `EVT_INCLINACAO_PERIGOSA`, `EVT_INCLINACAO_NORMAL`: produzidos pela Task
 *       Inclinação (`task_inclinacao_transicao`) na transição confirmada.
 * ------------------------------------------------------------------------- */
typedef enum {
    EVT_FREIO_ACIONADO = 0,
    EVT_FREIO_SOLTO,
    EVT_ASSIST_BOTAO,          /* reservado: não produzido por nenhum módulo */
    EVT_INCLINACAO_PERIGOSA,   /* Task Inclinação: false -> true             */
    EVT_INCLINACAO_NORMAL,
} evento_tipo_t;

/* ---------------------------------------------------------------------------
 * Item da fila de eventos. Copiado por valor para a fila; o produtor não
 * precisa manter a variável após o envio.
 * ------------------------------------------------------------------------- */
typedef struct {
    evento_tipo_t tipo;
    int64_t       t_us;        /* `esp_timer_get_time()` no envio, em us */
} evento_t;

/* Tamanho do item, em bytes. A fila de eventos deve ser criada com este
 * tamanho de item (`xQueueCreate`/`xQueueCreateStatic`). */
#define EVENTO_ITEM_SIZE   (sizeof(evento_t))
