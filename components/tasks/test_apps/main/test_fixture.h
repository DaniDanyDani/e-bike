/*
 * ============================================================================
 *  test_fixture.h  -  Interface da fixture comum aos testes do tasks
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Expõe aos cinco arquivos de teste (test_task_freio.c, test_task_roda.c,
 *    test_task_inclinacao.c, test_task_assistencia.c e
 *    test_task_telemetria.c) as filas (*queues*) criadas pela fixture e as
 *    duas funções auxiliares de montagem e desmontagem. A implementação, com
 *    o único par `setUp`/`tearDown` do app, está em test_fixture.c.
 *
 *  CONTEXTO
 *    Task principal do ESP-IDF (`main`), na qual o Unity executa os testes.
 *
 *  RECURSOS COMPARTILHADOS
 *    | Recurso          | Tipo       | Quem escreve       | Quem lê                 | Proteção          |
 *    |------------------|------------|--------------------|-------------------------|-------------------|
 *    | `g_q_isr_freio`  | fila       | `setUp`, desmontar | testes; ISR do freio    | sequencial (1)    |
 *    | `g_q_isr_botao`  | fila       | `setUp`, desmontar | testes; ISR do botão    | sequencial (1)    |
 *    | `g_q_eventos`    | fila       | `setUp`, desmontar | testes; tasks           | sequencial (1)    |
 *    | `g_q_telemetria` | fila       | `setUp`, desmontar | testes; tasks           | sequencial (1)    |
 *    (1) O identificador só é alterado pela task do Unity, entre os testes.
 *    "Escreve" refere-se ao identificador (criação e exclusão da fila); o
 *    conteúdo de cada fila é protegido internamente pelo FreeRTOS.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    Nenhuma função desta interface pode ser chamada de ISR.
 * ============================================================================
 */
#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_log.h"

/*
 * Filas criadas em `setUp` e excluídas em `fixture_desmontar_tudo`
 * (NULL entre os testes). Fluxo de cada uma no firmware:
 *   `g_q_isr_freio` : ISR do freio (sensors_irq.c) -> Task Freio.
 *   `g_q_isr_botao` : ISR do botão (sensors_irq.c) -> Task Assistência.
 *   `g_q_eventos`   : Task Freio e Task Inclinação -> Task Assistência.
 *   `g_q_telemetria`: Task Roda -> Task Telemetria.
 * Nos testes, o próprio teste pode atuar como produtor ou consumidor.
 */
extern QueueHandle_t g_q_isr_freio;   /* ISR do freio  -> Task Freio                     */
extern QueueHandle_t g_q_isr_botao;   /* ISR do botão  -> Task Assistência               */
extern QueueHandle_t g_q_eventos;     /* Task Freio e Task Inclinação -> Task Assistência */
extern QueueHandle_t g_q_telemetria;  /* Task Roda     -> Task Telemetria                */

/**
 * @brief Ajusta o nível de log de todos os módulos exercitados pelos testes.
 *
 * @param nivel Nível aplicado às etiquetas `task_freio`, `task_roda`,
 *              `sensors_irq`, `actuators`, `bike_state`, `task_inclinacao`,
 *              `sensors`, `task_assistencia` e `task_telemetria`.
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueante. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Configuração global de log do ESP-IDF (afeta todas as tasks).
 */
void fixture_silenciar_modulos(esp_log_level_t nivel);

/**
 * @brief Para as tasks, libera os módulos e exclui as filas, deixando o
 *        sistema pronto para uma nova montagem.
 *
 * A ordem das chamadas está descrita em test_fixture.c. Todas as chamadas
 * ignoram o retorno, de modo que a função pode ser executada com qualquer
 * subconjunto de módulos ativo.
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante enquanto as funções `*_stop` aguardam o
 * término das tasks. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * As quatro filas `g_q_*` e o estado interno de bike_state, actuators,
 * sensors, sensors_irq e das cinco tasks.
 */
void fixture_desmontar_tudo(void);
