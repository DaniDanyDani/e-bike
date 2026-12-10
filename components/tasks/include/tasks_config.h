/*
 * ============================================================================
 *  tasks_config.h  -  Prioridades, pilhas e filas de TODAS as tasks
 * ============================================================================
 *  Concentrar os números num arquivo só permite revisar a arquitetura de
 *  uma vez e ver se as prioridades fazem sentido em conjunto.
 * ============================================================================
 */
#pragma once

#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"

/* ------------------------------- PRIORIDADES --------------------------------
 * Maior número = maior prioridade. As tasks do sistema (Wi-Fi, esp_timer, IPC)
 * rodam com prioridades bem mais altas que todas as nossas; estas valem entre
 * si. A task main (app_main) roda em 1.
 *   FREIO 4        o freio NUNCA pode esperar a assistência terminar.
 *   RODA 3         mede a velocidade em período fixo (500 ms).
 *   ASSISTENCIA 3  igual à Roda: ambas são periódicas e curtas, dividem a CPU
 *                  em fatias sem uma starvar a outra.
 *   INCLINACAO 2   leitura lenta (200 ms) e tolerante a atraso.
 *   TELEMETRIA 1   a mais baixa: só roda quando ninguém mais precisa.
 * ---------------------------------------------------------------------------*/
#define PRIO_FREIO         4
#define PRIO_RODA          3
#define PRIO_ASSISTENCIA   3
#define PRIO_INCLINACAO    2
#define PRIO_TELEMETRIA    1

/* Arredonda PARA CIMA ms -> ticks. pdMS_TO_TICKS arredonda para BAIXO: 25 ms
 * virariam 2 ticks (20 ms) com tick de 10 ms, menos que a janela do contato. */
#define MS_PARA_TICKS_CEIL(ms)   ((((TickType_t)(ms)) + portTICK_PERIOD_MS - 1U) / portTICK_PERIOD_MS)

/* ------------------------------- TASK FREIO -------------------------------- */

/* Pilha: a task usa ESP_LOGx (printf consome ~1 KB de pilha) e uma cópia do
 * estado da bicicleta (~40 bytes). 3072 bytes dão folga; o teste "pilha"
 * confere a sobra real com uxTaskGetStackHighWaterMark. */
#define STACK_FREIO_BYTES          3072U

/* Margem somada à janela de debounce do pino do freio (ver Kconfig). O pino
 * só é relido DEPOIS de a janela terminar, para o contato já ter assentado. */
#define FREIO_MARGEM_ASSENTAR_MS   5U
#define FREIO_ASSENTAR_MS          ((unsigned)CONFIG_BIKE_FREIO_DEBOUNCE_MS + FREIO_MARGEM_ASSENTAR_MS)

/* Período da reavaliação sem eventos. 100 ms: rápido para reagir à queda de
 * velocidade, e lento o bastante para custar quase nada de CPU. */
#define FREIO_REAVALIAR_MS         100U

/* Abaixo desta velocidade não há energia útil para recuperar (a tensão
 * gerada é baixa demais) e o carregador não deve ser acionado.
 * Hardware real: o limite viria da tensão mínima do conversor DC-DC. */
#define VELOCIDADE_MIN_REGEN_KMH   5.0f

/* ------------------------------ FILAS (tamanhos) ---------------------------
 * ISR do freio -> Task Freio: a janela de 20 ms limita a ~1 evento por 20 ms;
 * a Task Freio leva ~30 ms por evento: no pior caso acumulam 2-3. Folga: 4.
 * ISR do botão -> Assistência: mesma conta. 4.
 * Eventos -> Assistência: vêm de várias tasks (Freio, Inclinação, botão). 8.
 * ---------------------------------------------------------------------------*/
#define FILA_FREIO_ISR_LEN   4U
#define FILA_BOTAO_ISR_LEN   4U
#define FILA_EVENTOS_LEN     8U

/* ------------------------------- TASK RODA --------------------------------- */

/* Pilha: mesma conta da Task Freio (ESP_LOGx ~1 KB + variáveis locais, entre
 * elas a janela móvel de velocidade, ~140 bytes). Confirmado no teste "pilha". */
#define STACK_RODA_BYTES            3072U

/* Período da medição. 500 ms (especificação do projeto): rápido o bastante
 * para o controle de assistência e lento o bastante para juntar pulsos. */
#define RODA_PERIODO_MS             500U
/* Mínimo aceito em cfg->periodo_ms: abaixo disso o ruído de quantização
 * (um pulso a mais ou a menos) domina a medição. */
#define RODA_PERIODO_MIN_MS         50U

/* Só coleta se o intervalo REAL desde a última coleta for pelo menos esta
 * fração do período. Evita calcular velocidade em intervalos minúsculos
 * (ex.: ciclos em rajada depois de um atraso), em que 1 pulso viraria um
 * valor enorme. Os pulsos NÃO se perdem: ficam no contador do sensor. */
#define RODA_INTERVALO_MIN_PCT      50U

/* Acima disto a amostra é descartada como defeito (ruído que passou do
 * debounce). Nenhuma bicicleta, nem elétrica, chega perto de 80 km/h. */
#define VELOCIDADE_MAX_PLAUSIVEL_KMH  80.0f

/* Fila Roda -> Telemetria: a Roda produz 2 amostras/s e a Telemetria
 * consome 1 vez/s esvaziando tudo; 4 posições cobrem 2 s de atraso dela. */
#define FILA_TELEMETRIA_LEN         4U

/* ----------------------------- TASK INCLINAÇÃO ----------------------------- */

/* Mesma pilha das outras tasks (ESP_LOGx ~1 KB). Confirmado no teste "pilha". */
#define STACK_INCLINACAO_BYTES        3072U

/* Período de leitura: 200 ms (especificação). Com 3 amostras para confirmar,
 * a mudança é aceita em ~600 ms. A esfera do KY-020 quica mais rápido que
 * isso; um tombo real dura mais. */
#define INCLINACAO_PERIODO_MS         200U
/* Mínimo aceito em cfg->periodo_ms (abaixo disso, mais CPU sem ganho). */
#define INCLINACAO_PERIODO_MIN_MS     20U

/* ------------------------------ TASK ASSISTÊNCIA --------------------------- */

/* 4096 bytes: 1 KB a mais que as outras. Esta task usa o ESP_LOGx, o cálculo de
 * temperatura em float (via sensors_temperatura_ler) e mais variáveis locais.
 * Confirmado no teste "pilha" com uxTaskGetStackHighWaterMark. */
#define STACK_ASSISTENCIA_BYTES     4096U

/* Ciclo de controle: 50 ms. Rápido o bastante para a rampa ser suave
 * (5 % por ciclo) e para os cortes reagirem em até 2 ciclos; lento o bastante
 * para custar pouca CPU. */
#define ASSIST_PERIODO_MS           50U
#define ASSIST_PERIODO_MIN_MS       20U

/* Temperatura muda devagar: 1 leitura por segundo basta. */
#define ASSIST_TEMP_PERIODO_MS      1000U

/* Botão do guidão: 2 amostras iguais (100 ms) confirmam. É humano e lento;
 * 100 ms é imperceptível e descarta toques espúrios. */
#define ASSIST_BOTAO_AMOSTRAS       2U

/* Leituras de temperatura inválidas seguidas até declarar o sensor com
 * defeito (3 s). Uma falha isolada do ADC não bloqueia o motor. */
#define ASSIST_TEMP_FALHAS_MAX      3U

/* ------------------------------ TASK TELEMETRIA ---------------------------- */

/* 4096 bytes: o snprintf com float (%.1f) usa muita pilha, e a task guarda
 * o buffer da linha (384 bytes) e até 16 amostras da Roda. Confirmado no
 * teste "pilha". */
#define STACK_TELEMETRIA_BYTES      4096U

/* Um relatório por segundo (especificação). */
#define TELEMETRIA_PERIODO_MS       1000U
/* Mínimo aceito em cfg->periodo_ms: deve ser MAIOR que 1 tick (senão o valor
 * "abaixo do mínimo" cairia em 0, que significa "padrão"). */
#define TELEMETRIA_PERIODO_MIN_MS   50U

/* Tamanho do buffer da linha. Pior caso calculado: ~320 caracteres (quatro
 * floats no maior valor, 42 caracteres cada, e todos os inteiros no máximo).
 * 384 dá folga; linha maior que isso é descartada, nunca truncada. */
#define TELEMETRIA_LINHA_MAX        384U

/* Amostras da Roda lidas por ciclo. Deve ser >= FILA_TELEMETRIA_LEN, senão
 * sobrariam amostras na fila sem nunca serem consumidas. */
#define TELEMETRIA_AMOSTRAS_MAX     16U