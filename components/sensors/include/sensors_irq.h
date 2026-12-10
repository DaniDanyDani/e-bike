/*
 * ============================================================================
 *  sensors_irq.h  -  Sensores por INTERRUPÇÃO: freio, botão e Hall
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *  --------------------
 *  Transforma bordas elétricas em EVENTOS (freio, botão) e em um CONTADOR
 *  (Hall). Não decide nada: Task Freio, Task Assistência e Task Roda reagem.
 *
 *  COMO A ISR SE COMUNICA
 *  ----------------------
 *   - Freio e botão: ISR -> fila de eventos (sensors_evt_t) -> task.
 *   - Hall: ISR incrementa um contador protegido por portMUX; a Task Roda o
 *     "coleta" a cada 500 ms.
 *
 *  POR QUE A ISR SÓ SINALIZA (restrições de ISR)
 *  ---------------------------------------------
 *   1. ISR roda com prioridade acima de TODAS as tasks: enquanto ela executa,
 *      nenhuma task, nem a do freio, roda. Tem que durar microssegundos.
 *   2. ISR não pode BLOQUEAR: não há "task atual" para colocar em espera.
 *      Por isso nada de mutex, vTaskDelay, xQueueSend (versão normal) ou
 *      esperar por fila cheia.
 *   3. Por isso as variantes FromISR (xQueueSendFromISR): elas nunca
 *      bloqueiam; se a fila estiver cheia, devolvem erro na hora.
 *   4. Nada de printf/ESP_LOGx na ISR: formatação é lenta e usa locks.
 *   5. A pilha da ISR é pequena (limite configurável no menuconfig).
 *   Por isso a lógica de verdade (ligar relé, calcular velocidade) fica na
 *   TASK, e a ISR só marca "aconteceu" e sai.
 *
 *  REGRA DE USO DO FREIO/BOTÃO (debounce em duas camadas)
 *  ------------------------------------------------------
 *   Camada 1 (ISR): descarta bordas dentro de uma janela após a última aceita.
 *   Camada 2 (task): ao receber o evento, ESPERA a janela e RELÊ o pino com
 *   sensors_freio_acionado(). O nível capturado na ISR (ativo_na_isr) é só
 *   informativo: pode ter sido lido no meio do ruído.
 *
 *  SIMBÓLICO x HARDWARE REAL
 *  -------------------------
 *   Freio real: sensor Hall ou chave no cabo do manete, com filtro RC em
 *   hardware. Roda real: ímãs múltiplos no aro ou sensor de cadência.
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

typedef enum {
    SENSORS_EVT_FREIO = 0,
    SENSORS_EVT_BOTAO,
} sensors_evt_tipo_t;

/** Evento enviado pela ISR. */
typedef struct {
    sensors_evt_tipo_t tipo;
    int64_t            t_us;           /* esp_timer_get_time() na ISR      */
    bool               ativo_na_isr;   /* INFORMATIVO: releia o pino       */
} sensors_evt_t;

/** Tamanho do item da fila. A fila DEVE ser criada com este tamanho:
 *  um tamanho errado corrompe memória sem avisar.
 *      QueueHandle_t q = xQueueCreate(8, SENSORS_EVT_ITEM_SIZE); */
#define SENSORS_EVT_ITEM_SIZE   (sizeof(sensors_evt_t))

/**
 * @param fila_freio  recebe os eventos do FREIO  (consumidor: Task Freio)
 * @param fila_botao  recebe os eventos do BOTÃO  (consumidor: Task Assistência)
 *        Uma fila por consumidor: se duas tasks lessem a mesma fila, uma
 *        roubaria os eventos da outra. Ambas devem ter itens de
 *        SENSORS_EVT_ITEM_SIZE bytes. Podem ser a mesma fila SÓ em testes.
 * @return ESP_ERR_INVALID_ARG se qualquer fila for NULL.
 */
esp_err_t sensors_irq_init(QueueHandle_t fila_freio, QueueHandle_t fila_botao);

/** @brief Desarma e remove as ISRs. (Não desinstala o serviço de ISR de GPIO,
 *  que é compartilhado.) */
esp_err_t sensors_irq_deinit(void);

/** @brief Nível REAL do freio (use após o evento + espera da janela). */
esp_err_t sensors_freio_acionado(bool *acionado);

/** @brief Nível REAL do botão de assistência. */
esp_err_t sensors_botao_pressionado(bool *pressionado);

/** @brief Pulsos do Hall desde a última coleta; ZERA o contador.
 *  Ler e zerar são feitos de forma atômica (não perde pulso). */
esp_err_t sensors_hall_pulsos_coletar(uint32_t *pulsos);

/** @brief Eventos descartados porque a fila estava cheia (acumulado). */
esp_err_t sensors_eventos_perdidos_obter(uint32_t *perdidos);

/* ---------------------------- lógica PURA --------------------------------- */

/** A borda em agora_us deve ser aceita, dada a última aceita em ultimo_us?
 *  - ultimo_us < 0 significa "nunca houve": aceita.
 *  - aceita quando (agora - ultimo) >= janela.
 *  - se o relógio "voltou" (agora < ultimo), rejeita. */
bool sensors_janela_aceita(int64_t ultimo_us, int64_t agora_us, int64_t janela_us);

#ifdef __cplusplus
}
#endif