/*
 * ============================================================================
 *  task_telemetria.h  -  Task Telemetria (prioridade 1)
 * ============================================================================
 *  PAPEL: a cada TELEMETRIA_PERIODO_MS, junta o estado da bicicleta com as
 *  amostras da Roda e escreve UMA linha de texto.
 *
 *  COM QUEM SE COMUNICA
 *   Entradas : bike_state (snapshot) e fila_telemetria (amostra_roda_t,
 *              produzida pela Task Roda)
 *   Saída    : o "escritor" (console/UART por padrão; injetável em testes)
 *
 *  FORMATO DA LINHA (chave=valor, separado por espaço, sem '\n' na função):
 *   TEL t=<ms> vel=<km/h> vmed=<km/h> vmax=<km/h> n=<amostras> pulsos=<n>
 *       frenagens=<n> freio=<0|1> carreg=<0|1> botao=<0|1> assist=<0|1>
 *       duty=<%> incl=<0|1> temp=<°C>
 *   t      : ms desde o boot (buracos indicam ciclos sem estado)
 *   vel    : velocidade instantânea (bike_state)
 *   vmed   : média PONDERADA PELO TEMPO das amostras do último ciclo
 *   vmax   : máximo das amostras do último ciclo
 *   n      : amostras válidas usadas em vmed/vmax (0 = a Roda não enviou)
 *   assist : 1 = motor efetivamente ligado; botao: botão do guidão apertado
 *
 *  SIMBÓLICO x HARDWARE REAL: aqui o destino é a UART do console. Num sistema
 *  real seria MQTT/BLE (o escritor é o ponto de troca) com bufferização
 *  quando offline.
 * ============================================================================
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "bike_state.h"
#include "tasks_amostras.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Destino da linha. 'linha' NÃO tem '\n' e NÃO é terminada em NUL garantidamente
 *  além de 'tamanho'. Chamado no contexto da Task Telemetria: pode demorar sem
 *  prejudicar o período, mas não deve bloquear para sempre. */
typedef void (*telemetria_escritor_t)(const char *linha, size_t tamanho, void *ctx);

typedef struct {
    QueueHandle_t         fila_telemetria;  /* itens de AMOSTRA_RODA_ITEM_SIZE        */
    uint32_t              periodo_ms;       /* 0 = TELEMETRIA_PERIODO_MS; múltiplo do tick */
    telemetria_escritor_t escritor;         /* NULL = console (UART0)                  */
    void                 *escritor_ctx;     /* repassado ao escritor                   */
} task_telemetria_cfg_t;

typedef struct {
    uint32_t ciclos;
    uint32_t ciclos_atrasados;    /* xTaskDelayUntil não precisou esperar        */
    uint32_t linhas_enviadas;
    uint32_t linhas_descartadas;  /* linha não coube no buffer                   */
    uint32_t amostras_consumidas; /* amostras lidas da fila da Roda              */
    uint32_t falhas;              /* ciclos sem estado disponível                */
} task_telemetria_stats_t;

/** Estatísticas das amostras da Roda em um ciclo. */
typedef struct {
    uint32_t n;                   /* amostras válidas usadas                     */
    float    vel_media_kmh;       /* média ponderada pelo tempo                  */
    float    vel_max_kmh;
} telemetria_agregado_t;

esp_err_t task_telemetria_start(const task_telemetria_cfg_t *cfg);
esp_err_t task_telemetria_stop(void);
esp_err_t task_telemetria_stats_obter(task_telemetria_stats_t *stats);
uint32_t  task_telemetria_stack_livre_bytes(void);

/* ---------------------------- lógica PURA --------------------------------- */

/** Média (ponderada pelo intervalo) e máximo das amostras. Amostras com
 *  velocidade NaN, infinita ou negativa são ignoradas. Sem amostras válidas:
 *  tudo zero. Se todos os intervalos forem 0, usa a média simples. */
telemetria_agregado_t telemetria_agregar(const amostra_roda_t *amostras, size_t n);

/** Escreve a linha em buf. Devolve o COMPRIMENTO (sem o NUL) ou -1 se algum
 *  ponteiro for NULL, tamanho = 0 ou a linha não couber (nunca estoura buf). */
int telemetria_formatar_linha(char *buf, size_t tamanho, int64_t t_ms,
                              const estado_bicicleta_t *estado,
                              const telemetria_agregado_t *agregado);

#ifdef __cplusplus
}
#endif