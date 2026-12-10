/*
 * ============================================================================
 *  tasks_config.h  -  Prioridades, pilhas, períodos e tamanhos de fila de
 *                     todas as tasks do componente
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Concentra, em um único arquivo, os parâmetros de escalonamento e de
 *    dimensionamento das cinco tasks (Freio, Roda, Inclinação, Assistência e
 *    Telemetria). A concentração permite revisar a arquitetura de uma só vez
 *    e verificar a coerência das prioridades entre si. Os parâmetros físicos
 *    ajustáveis (roda, rampas, limites térmicos) ficam no Kconfig.projbuild
 *    deste componente; os aqui definidos são decisões de projeto fixas.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhum: o arquivo contém apenas macros avaliadas em tempo de
 *    compilação. Não declara variáveis nem funções.
 *
 *  RECURSOS COMPARTILHADOS
 *    Nenhum. As filas (*queues*) dimensionadas aqui são criadas fora do
 *    componente (`main.c: app_main` e `test_fixture.c: setUp`).
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS (usuários obtidos por busca)
 *    - task_freio.c, task_roda.c, task_inclinacao.c, task_assistencia.c,
 *      task_telemetria.c: prioridade, pilha, período e limites de cada task.
 *    - main.c: tamanhos das quatro filas (`FILA_*_LEN`).
 *    - test_apps do tasks: filas da fixture, períodos mínimos, limites de
 *      plausibilidade e margens de pilha.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    Os valores supõem o tique (*tick*) do FreeRTOS a 100 Hz
 *    (`CONFIG_FREERTOS_HZ`), isto é, `portTICK_PERIOD_MS` = 10 ms. Os
 *    períodos são conferidos contra o tique por `_Static_assert` nos
 *    arquivos de cada task.
 * ============================================================================
 */
#pragma once

#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"

/* ------------------------------- PRIORIDADES --------------------------------
 * Número maior indica prioridade maior. As tasks internas do ESP-IDF (por
 * exemplo, `esp_timer`, prioridade `ESP_TASK_TIMER_PRIO` = máximo - 3)
 * executam acima de todas as tasks deste componente; as prioridades abaixo
 * valem apenas entre si. A task principal (`app_main`) executa com
 * prioridade 1 (`ESP_TASK_MAIN_PRIO`).
 *   FREIO 4        o tratamento do freio nunca deve aguardar a Assistência.
 *   RODA 3         mede a velocidade em período fixo (500 ms).
 *   ASSISTENCIA 3  igual à Roda: ambas são periódicas e curtas e, com a mesma
 *                  prioridade, compartilham a CPU sem que uma impeça a
 *                  execução da outra (*starvation*).
 *   INCLINACAO 2   leitura lenta (200 ms) e tolerante a atraso.
 *   TELEMETRIA 1   a mais baixa: executa apenas quando nenhuma outra task
 *                  deste componente está pronta.
 * Usadas em `xTaskCreateStatic` e no log de início de cada `task_*_start`.
 * ---------------------------------------------------------------------------*/
#define PRIO_FREIO         4
#define PRIO_RODA          3
#define PRIO_ASSISTENCIA   3
#define PRIO_INCLINACAO    2
#define PRIO_TELEMETRIA    1

/* ---------------------------------------------------------------------------
 * Converte milissegundos em *ticks* com arredondamento para cima.
 *
 * Justificativa: `pdMS_TO_TICKS` arredonda para baixo; com tique de 10 ms,
 * 25 ms resultariam em 2 *ticks* (20 ms), valor inferior à janela de
 * assentamento do contato do freio (`FREIO_ASSENTAR_MS`). Usada nos prazos
 * de `task_*_stop`, na espera de assentamento da Task Freio e em testes.
 * ------------------------------------------------------------------------- */
#define MS_PARA_TICKS_CEIL(ms)   ((((TickType_t)(ms)) + portTICK_PERIOD_MS - 1U) / portTICK_PERIOD_MS)

/* ------------------------------- TASK FREIO -------------------------------- */

/* ---------------------------------------------------------------------------
 * Pilha da Task Freio, em bytes (no porte do ESP32, `StackType_t` tem 1
 * byte, de modo que o número de elementos de `s_stack` coincide com o de
 * bytes). A task usa `ESP_LOGx` (a formatação de `printf` consome cerca de
 * 1 KB de pilha) e mantém uma cópia local de `estado_bicicleta_t` (32
 * bytes). 3072 bytes deixam folga; o teste "a pilha da task tem sobra
 * depois de um ciclo completo" confere a sobra real com
 * `uxTaskGetStackHighWaterMark`.
 * ------------------------------------------------------------------------- */
#define STACK_FREIO_BYTES          3072U

/* ---------------------------------------------------------------------------
 * Margem, em ms, somada à janela anti-ressalto do pino do freio
 * (`CONFIG_BIKE_FREIO_DEBOUNCE_MS`, padrão 20 ms, componente sensors). O
 * pino só é relido depois do fim da janela, com o contato já assentado.
 * Com o padrão, `FREIO_ASSENTAR_MS` vale 25 ms.
 * ------------------------------------------------------------------------- */
#define FREIO_MARGEM_ASSENTAR_MS   5U
#define FREIO_ASSENTAR_MS          ((unsigned)CONFIG_BIKE_FREIO_DEBOUNCE_MS + FREIO_MARGEM_ASSENTAR_MS)

/* ---------------------------------------------------------------------------
 * Período, em ms, da reavaliação do freio na ausência de eventos (timeout
 * de `xQueueReceive` na Task Freio). 100 ms: rápido o bastante para reagir
 * à queda de velocidade durante a frenagem e lento o bastante para ter
 * custo de CPU desprezível.
 * ------------------------------------------------------------------------- */
#define FREIO_REAVALIAR_MS         100U

/* ---------------------------------------------------------------------------
 * Velocidade mínima, em km/h, para acionar o carregador regenerativo.
 * Abaixo dela não há energia útil a recuperar (a tensão gerada é baixa
 * demais). Usada por `task_freio_decidir`. Em hardware real, o limite
 * decorreria da tensão mínima de entrada do conversor CC-CC.
 * ------------------------------------------------------------------------- */
#define VELOCIDADE_MIN_REGEN_KMH   5.0f

/* ------------------------------ FILAS (tamanhos) ---------------------------
 * Tamanhos, em itens, das filas criadas por `app_main` e pela fixture.
 * ISR do freio -> Task Freio: a janela anti-ressalto de 20 ms limita a
 *   chegada a cerca de um evento a cada 20 ms; a Task Freio leva cerca de
 *   30 ms por evento (assentamento de 25 ms mais o processamento). No pior
 *   caso acumulam-se 2 a 3 eventos; com folga, 4.
 * ISR do botão -> Task Assistência: mesmo cálculo; 4.
 * Eventos -> Task Assistência: dois produtores (Task Freio e Task
 *   Inclinação); 8.
 * ---------------------------------------------------------------------------*/
#define FILA_FREIO_ISR_LEN   4U
#define FILA_BOTAO_ISR_LEN   4U
#define FILA_EVENTOS_LEN     8U

/* ------------------------------- TASK RODA --------------------------------- */

/* ---------------------------------------------------------------------------
 * Pilha da Task Roda, em bytes. Mesmo cálculo da Task Freio (`ESP_LOGx`,
 * cerca de 1 KB) mais as variáveis locais, entre elas a janela móvel
 * `roda_janela_t` (132 bytes). Conferida pelo teste "a pilha da task tem
 * sobra depois de varios ciclos" (test_task_roda.c).
 * ------------------------------------------------------------------------- */
#define STACK_RODA_BYTES            3072U

/* ---------------------------------------------------------------------------
 * Período nominal da medição de velocidade, em ms (especificação do
 * projeto): rápido o bastante para o controle da assistência e lento o
 * bastante para acumular pulsos. Usado quando `task_roda_cfg_t::periodo_ms`
 * vale 0.
 * ------------------------------------------------------------------------- */
#define RODA_PERIODO_MS             500U
/* Período mínimo aceito em `cfg->periodo_ms`, em ms: abaixo dele o erro de
 * quantização (um pulso a mais ou a menos) domina a medição. */
#define RODA_PERIODO_MIN_MS         50U

/* ---------------------------------------------------------------------------
 * Fração mínima do período, em %, que o intervalo real desde a última
 * coleta deve atingir para que a coleta ocorra (`roda_intervalo_valido`).
 * Evita calcular a velocidade sobre intervalos muito curtos (por exemplo,
 * ciclos em sequência após um atraso), nos quais um único pulso produziria
 * um valor elevado. Os pulsos não se perdem: permanecem no contador do
 * sensor até a coleta seguinte.
 * ------------------------------------------------------------------------- */
#define RODA_INTERVALO_MIN_PCT      50U

/* ---------------------------------------------------------------------------
 * Velocidade máxima plausível, em km/h. Amostras acima deste valor são
 * descartadas como defeito (ruído que passou pelo filtro anti-ressalto).
 * Nenhuma bicicleta, elétrica ou não, aproxima-se de 80 km/h em uso normal.
 * ------------------------------------------------------------------------- */
#define VELOCIDADE_MAX_PLAUSIVEL_KMH  80.0f

/* ---------------------------------------------------------------------------
 * Fila Roda -> Telemetria, em itens: a Roda produz 2 amostras/s e a
 * Telemetria consome uma vez por segundo, esvaziando a fila; 4 posições
 * cobrem 2 s de atraso da Telemetria.
 * ------------------------------------------------------------------------- */
#define FILA_TELEMETRIA_LEN         4U

/* ----------------------------- TASK INCLINAÇÃO ----------------------------- */

/* Pilha da Task Inclinação, em bytes: mesmo valor das demais tasks
 * (`ESP_LOGx`, cerca de 1 KB). Conferida pelo teste "a pilha da task tem
 * sobra depois de varias confirmacoes" (test_task_inclinacao.c). */
#define STACK_INCLINACAO_BYTES        3072U

/* ---------------------------------------------------------------------------
 * Período de leitura do sensor de inclinação, em ms (especificação). Com 3
 * leituras para confirmar (`CONFIG_BIKE_INCLINACAO_AMOSTRAS_CONFIRMACAO`,
 * padrão do componente sensors), a mudança é aceita em cerca de 600 ms. A
 * esfera do KY-020 ressalta em intervalos menores; uma queda real dura mais.
 * ------------------------------------------------------------------------- */
#define INCLINACAO_PERIODO_MS         200U
/* Período mínimo aceito em `cfg->periodo_ms`, em ms (abaixo dele, maior
 * consumo de CPU sem ganho de detecção). */
#define INCLINACAO_PERIODO_MIN_MS     20U

/* ------------------------------ TASK ASSISTÊNCIA --------------------------- */

/* ---------------------------------------------------------------------------
 * Pilha da Task Assistência, em bytes: 1 KB acima das demais. A task usa
 * `ESP_LOGx`, o cálculo de temperatura em ponto flutuante (via
 * `sensors_temperatura_ler`) e mais variáveis locais. Conferida pelo teste
 * "a pilha da task tem sobra depois de varios cenarios"
 * (test_task_assistencia.c) com `uxTaskGetStackHighWaterMark`.
 * ------------------------------------------------------------------------- */
#define STACK_ASSISTENCIA_BYTES     4096U

/* ---------------------------------------------------------------------------
 * Ciclo de controle da Assistência, em ms: rápido o bastante para a rampa
 * ser suave (passo padrão de 5 % por ciclo) e para os cortes reagirem em até
 * dois ciclos; lento o bastante para consumir pouca CPU.
 * `ASSIST_PERIODO_MIN_MS` é o mínimo aceito em `cfg->periodo_ms`.
 * ------------------------------------------------------------------------- */
#define ASSIST_PERIODO_MS           50U
#define ASSIST_PERIODO_MIN_MS       20U

/* Período de leitura da temperatura, em ms. A temperatura varia lentamente:
 * uma leitura por segundo basta. Deve ser múltiplo de `ASSIST_PERIODO_MS`. */
#define ASSIST_TEMP_PERIODO_MS      1000U

/* ---------------------------------------------------------------------------
 * Leituras iguais e consecutivas do botão do guidão exigidas pelo filtro
 * anti-ressalto: 2 amostras (100 ms com o ciclo de 50 ms). O acionamento é
 * humano e lento; 100 ms são imperceptíveis e descartam toques espúrios.
 * ------------------------------------------------------------------------- */
#define ASSIST_BOTAO_AMOSTRAS       2U

/* ---------------------------------------------------------------------------
 * Leituras de temperatura inválidas e consecutivas até declarar o sensor
 * com defeito (3 leituras, 3 s com o período padrão). Uma falha isolada do
 * ADC não bloqueia o motor.
 * ------------------------------------------------------------------------- */
#define ASSIST_TEMP_FALHAS_MAX      3U

/* ------------------------------ TASK TELEMETRIA ---------------------------- */

/* ---------------------------------------------------------------------------
 * Pilha da Task Telemetria, em bytes: o `snprintf` com ponto flutuante
 * (`%.1f`) consome muita pilha, e a task mantém o buffer da linha
 * (`TELEMETRIA_LINHA_MAX`, 384 bytes) e até `TELEMETRIA_AMOSTRAS_MAX` (16)
 * amostras da Roda. Conferida pelo teste "a pilha da task tem sobra depois
 * de varios ciclos" (test_task_telemetria.c).
 * ------------------------------------------------------------------------- */
#define STACK_TELEMETRIA_BYTES      4096U

/* Período de emissão da linha de telemetria, em ms: uma linha por segundo
 * (especificação). */
#define TELEMETRIA_PERIODO_MS       1000U
/* Período mínimo aceito em `cfg->periodo_ms`, em ms: deve ser maior que um
 * tique; caso contrário, um valor abaixo do mínimo poderia ser confundido
 * com 0, que significa "usar o padrão". */
#define TELEMETRIA_PERIODO_MIN_MS   50U

/* ---------------------------------------------------------------------------
 * Tamanho do buffer da linha de telemetria, em bytes. Pior caso calculado:
 * cerca de 320 caracteres (quatro valores em ponto flutuante no maior valor
 * representável, 42 caracteres cada, e todos os inteiros no máximo). 384
 * bytes deixam folga; uma linha maior é descartada, nunca truncada.
 * ------------------------------------------------------------------------- */
#define TELEMETRIA_LINHA_MAX        384U

/* ---------------------------------------------------------------------------
 * Máximo de amostras da Roda lidas por ciclo da Telemetria. Deve ser maior
 * ou igual a `FILA_TELEMETRIA_LEN`; caso contrário, amostras poderiam
 * permanecer na fila sem consumo (verificado por `_Static_assert` em
 * task_telemetria.c).
 * ------------------------------------------------------------------------- */
#define TELEMETRIA_AMOSTRAS_MAX     16U
