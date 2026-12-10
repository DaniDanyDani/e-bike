/*
 * ============================================================================
 *  sensors_irq.h  -  API pública dos sensores lidos por interrupção:
 *                    freio, botão de assistência e Hall da roda
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Converte bordas elétricas em eventos (freio e botão) e em um contador
 *    de pulsos (Hall). Nenhuma decisão é tomada aqui: a Task Freio, a Task
 *    Assistência e a Task Roda reagem aos eventos e à contagem.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Rotinas de serviço de interrupção (ISR) do freio, do botão e do Hall,
 *    registradas no serviço de ISR por pino do driver GPIO, e funções de API
 *    executadas no contexto da task chamadora. Chamadores em produção
 *    (obtidos por busca):
 *      - main.c             : `sensors_irq_init` (em `app_main`, após
 *                             `sensors_init`); `sensors_eventos_perdidos_
 *                             obter` (bloco de diagnóstico periódico).
 *      - task_freio.c       : `sensors_freio_acionado`; consome a fila do
 *                             freio.
 *      - task_assistencia.c : `sensors_botao_pressionado`; esvazia a fila do
 *                             botão (apenas contabiliza os eventos).
 *      - task_roda.c        : `sensors_hall_pulsos_coletar` (a cada 500 ms).
 *
 *  COMUNICAÇÃO ENTRE ISR E TASKS
 *    - Freio e botão: ISR -> fila (*queue*) de eventos (`sensors_evt_t`) ->
 *      task. Fila do freio: produtor ISR do freio, consumidor Task Freio.
 *      Fila do botão: produtor ISR do botão, consumidor Task Assistência.
 *    - Hall: a ISR incrementa um contador protegido por seção crítica
 *      (`portMUX`); a Task Roda o coleta (lê e zera) periodicamente.
 *
 *  RECURSOS COMPARTILHADOS (definidos em sensors_irq.c)
 *  +-----------------------+--------------------+------------------------------+-------------------------------+----------------------------+
 *  | Recurso               | Tipo               | Quem escreve                 | Quem lê                       | Proteção                   |
 *  +-----------------------+--------------------+------------------------------+-------------------------------+----------------------------+
 *  | `s_hall_pulsos`       | `uint32_t` static  | `isr_hall`; `sensors_irq_    | `sensors_hall_pulsos_coletar` | seção crítica `s_mux`      |
 *  |                       |                    | init`; `..._coletar` (zera)  |                               | (`portMUX`, variante _ISR) |
 *  | `s_perdidos`          | `uint32_t` static  | `isr_entrada_digital`;       | `sensors_eventos_perdidos_    | seção crítica `s_mux`      |
 *  |                       |                    | `sensors_irq_init`           | obter`                        |                            |
 *  | `s_inicializado`      | `bool` static      | `sensors_irq_init`,          | todas as funções da API       | seção crítica `s_mux`      |
 *  |                       |                    | `sensors_irq_deinit`         |                               |                            |
 *  | fila do freio         | `QueueHandle_t`    | ISR do freio                 | Task Freio                    | primitiva do FreeRTOS      |
 *  | fila do botão         | `QueueHandle_t`    | ISR do botão                 | Task Assistência              | primitiva do FreeRTOS      |
 *  +-----------------------+--------------------+------------------------------+-------------------------------+----------------------------+
 *
 *  JUSTIFICATIVA DE PROJETO: A ISR APENAS SINALIZA
 *    1. Uma ISR executa com prioridade acima de todas as tasks: enquanto ela
 *       executa, nenhuma task (nem a do freio) executa naquele núcleo. Sua
 *       duração deve ser da ordem de microssegundos.
 *    2. Uma ISR não pode bloquear: não há task corrente a colocar em espera.
 *       Por isso não usa exclusão mútua (*mutex*), `vTaskDelay`,
 *       `xQueueSend` (variante comum) nem espera por fila cheia.
 *    3. As variantes `FromISR` (`xQueueSendFromISR`) nunca bloqueiam: com a
 *       fila cheia, devolvem erro imediatamente.
 *    4. Nenhum `printf` ou `ESP_LOGx` na ISR: a formatação é lenta e usa
 *       travas internas.
 *    5. A pilha de interrupção é pequena (tamanho definido no menuconfig).
 *    A lógica (ligar o relé, calcular a velocidade) fica, portanto, nas
 *    tasks; a ISR apenas registra a ocorrência e retorna.
 *
 *  FILTRO ANTI-RESSALTO DO FREIO E DO BOTÃO (duas camadas)
 *    Camada 1 (ISR): descarta bordas dentro de uma janela após a última
 *    aceita (`CONFIG_BIKE_FREIO_DEBOUNCE_MS`, `CONFIG_BIKE_BOTAO_DEBOUNCE_MS`).
 *    Camada 2 (task): ao receber o evento, a task aguarda a janela e relê o
 *    pino (`sensors_freio_acionado`). O nível capturado na ISR
 *    (`ativo_na_isr`) é apenas informativo, pois pode ter sido lido durante
 *    o ressalto.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - As funções da API não podem ser chamadas de ISR (usam
 *      `portENTER_CRITICAL` na variante de task e o sistema de log).
 *    - As filas devem existir antes de `sensors_irq_init`, com itens de
 *      `SENSORS_EVT_ITEM_SIZE` bytes, e só podem ser removidas após
 *      `sensors_irq_deinit`.
 *
 *  ELEMENTOS SIMBÓLICOS E EQUIVALENTE EM HARDWARE REAL
 *    Freio real: sensor Hall ou chave no cabo do manete, com filtro RC em
 *    hardware. Roda real: vários ímãs no aro ou sensor de cadência.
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

/* ---------------------------------------------------------------------------
 * Tipo do evento enviado pela ISR: indica qual entrada gerou a borda.
 * ------------------------------------------------------------------------- */
typedef enum {
    SENSORS_EVT_FREIO = 0,
    SENSORS_EVT_BOTAO,
} sensors_evt_tipo_t;

/* ---------------------------------------------------------------------------
 * Evento enviado pela ISR do freio ou do botão. Copiado por valor para a
 * fila (`xQueueSendFromISR`); nenhuma memória é compartilhada entre a ISR e
 * a task consumidora.
 * ------------------------------------------------------------------------- */
typedef struct {
    sensors_evt_tipo_t tipo;
    int64_t            t_us;           /* esp_timer_get_time() na ISR (us)  */
    bool               ativo_na_isr;   /* informativo: a task relê o pino   */
} sensors_evt_t;

/* ---------------------------------------------------------------------------
 * Tamanho do item das filas de eventos, em bytes. As filas devem ser criadas
 * com este tamanho: a fila copia exatamente esse número de bytes, e um
 * tamanho diferente corrompe memória sem aviso. Exemplo:
 *     QueueHandle_t q = xQueueCreate(8, SENSORS_EVT_ITEM_SIZE);
 * Usado em main.c (`xQueueCreateStatic`) e nos testes.
 * ------------------------------------------------------------------------- */
#define SENSORS_EVT_ITEM_SIZE   (sizeof(sensors_evt_t))

/**
 * @brief Configura os pinos do freio, do botão e do Hall, registra as ISRs e arma as interrupções.
 *
 * Uma fila por consumidor: se duas tasks lessem a mesma fila, uma retiraria
 * os eventos destinados à outra. As duas filas podem ser a mesma apenas em
 * testes.
 *
 * @param fila_freio Fila que recebe os eventos do freio (consumidor: Task Freio); itens de
 *                   `SENSORS_EVT_ITEM_SIZE` bytes. Pertence ao chamador e deve existir até
 *                   `sensors_irq_deinit`.
 * @param fila_botao Fila que recebe os eventos do botão (consumidor: Task Assistência); mesmos
 *                   requisitos de `fila_freio`.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se qualquer fila for NULL; ESP_ERR_INVALID_STATE se já
 *         inicializado; ou o erro do driver GPIO (por exemplo, ESP_ERR_NO_MEM ou
 *         ESP_ERR_NOT_FOUND na instalação do serviço de ISR).
 *
 * @par Contexto de execução
 * `app_main`, antes da criação das tasks. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Zera `s_hall_pulsos` e `s_perdidos` e marca `s_inicializado`, sob `s_mux` (`portMUX`).
 */
esp_err_t sensors_irq_init(QueueHandle_t fila_freio, QueueHandle_t fila_botao);

/**
 * @brief Desarma as interrupções e remove as ISRs; não desinstala o serviço de ISR de GPIO, que é compartilhado.
 *
 * @return ESP_OK; ESP_ERR_INVALID_STATE se não inicializado.
 *
 * @par Contexto de execução
 * Task chamadora (testes). Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Escreve `s_inicializado` sob `s_mux` (`portMUX`).
 */
esp_err_t sensors_irq_deinit(void);

/**
 * @brief Lê o nível real do pino do freio (a usar após o evento e a espera da janela).
 *
 * @param acionado Destino do resultado (pertence ao chamador): true se acionado.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `acionado` for NULL; ESP_ERR_INVALID_STATE sem init.
 *
 * @par Contexto de execução
 * Task Freio. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Lê `s_inicializado` sob `s_mux` (`portMUX`).
 */
esp_err_t sensors_freio_acionado(bool *acionado);

/**
 * @brief Lê o nível real do pino do botão de assistência.
 *
 * @param pressionado Destino do resultado (pertence ao chamador): true se pressionado.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `pressionado` for NULL; ESP_ERR_INVALID_STATE sem init.
 *
 * @par Contexto de execução
 * Task Assistência. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Lê `s_inicializado` sob `s_mux` (`portMUX`).
 */
esp_err_t sensors_botao_pressionado(bool *pressionado);

/**
 * @brief Devolve os pulsos do Hall acumulados desde a última coleta e zera o contador.
 *
 * Leitura e zeramento ocorrem na mesma seção crítica: nenhum pulso é perdido
 * entre as duas operações.
 *
 * @param pulsos Destino do resultado (pertence ao chamador).
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `pulsos` for NULL; ESP_ERR_INVALID_STATE sem init.
 *
 * @par Contexto de execução
 * Task Roda. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_hall_pulsos` sob `s_mux` (`portMUX`); escrito também por `isr_hall`.
 */
esp_err_t sensors_hall_pulsos_coletar(uint32_t *pulsos);

/**
 * @brief Devolve o total acumulado de eventos descartados porque a fila de destino estava cheia.
 *
 * @param perdidos Destino do resultado (pertence ao chamador).
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `perdidos` for NULL; ESP_ERR_INVALID_STATE sem init.
 *
 * @par Contexto de execução
 * Qualquer task (`app_main`, no diagnóstico periódico). Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * `s_perdidos` sob `s_mux` (`portMUX`); escrito também por `isr_entrada_digital`.
 */
esp_err_t sensors_eventos_perdidos_obter(uint32_t *perdidos);

/* ---------------------------- lógica pura --------------------------------- */

/**
 * @brief Decide se a borda em `agora_us` deve ser aceita, dada a última borda aceita em `ultimo_us`.
 *
 * Regras: `ultimo_us` < 0 significa "nenhuma borda anterior" e a borda é
 * aceita; caso contrário, aceita quando (`agora_us` - `ultimo_us`) >=
 * `janela_us`. Se o relógio "voltou" (`agora_us` < `ultimo_us`), a diferença
 * é negativa e a borda é rejeitada.
 *
 * @param ultimo_us Instante da última borda aceita, em us (-1 = nenhuma).
 * @param agora_us Instante da borda atual, em us.
 * @param janela_us Janela anti-ressalto, em us (0 aceita qualquer borda não anterior à última).
 * @return true se a borda deve ser aceita.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR (é chamada pelas ISRs). Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 */
bool sensors_janela_aceita(int64_t ultimo_us, int64_t agora_us, int64_t janela_us);

#ifdef __cplusplus
}
#endif
