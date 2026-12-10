/*
 * ============================================================================
 *  bike_state.c  -  Estado compartilhado da bicicleta protegido por mutex
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Implementa o repositório central de estado (`estado_bicicleta_t`) usado
 *    pelas tasks do sistema para trocar informações que não são eventos (por
 *    exemplo, velocidade, temperatura e estado do freio). Eventos pontuais
 *    trafegam por filas (*queues*) no componente `tasks`; este módulo guarda
 *    apenas o valor mais recente de cada grandeza.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhuma task nem ISR própria. Todo o código executa no contexto da task
 *    chamadora.
 *
 *  RECURSOS COMPARTILHADOS
 *  +------------------+------------------------+-------------------------------+------------------------------+---------------------------------+
 *  | Recurso          | Tipo                   | Quem escreve                  | Quem lê                      | Proteção                        |
 *  +------------------+------------------------+-------------------------------+------------------------------+---------------------------------+
 *  | `s_estado`       | `estado_bicicleta_t`   | `bike_state_set_*`,           | `bike_state_snapshot`        | `s_mutex`                       |
 *  |                  |                        | `bike_state_incrementar_      |                              |                                 |
 *  |                  |                        | frenagens`, `bike_state_init` |                              | (init: antes das tasks)         |
 *  | `s_mutex`        | `SemaphoreHandle_t`    | `bike_state_init`,            | `lock`, `unlock`,            | ordem de inicialização (nenhuma |
 *  |                  |                        | `bike_state_deinit`           | `bike_state_test_get_mutex`  | proteção em tempo de execução)  |
 *  | `s_mutex_buffer` | `StaticSemaphore_t`    | FreeRTOS (via `s_mutex`)      | FreeRTOS                     | gerido pelo kernel              |
 *  +------------------+------------------------+-------------------------------+------------------------------+---------------------------------+
 *
 *  Escritores e leitores em produção (obtidos por busca no código):
 *    - task_roda.c        : `bike_state_set_velocidade`.
 *    - task_freio.c       : `bike_state_snapshot`, `bike_state_set_freio`,
 *                           `bike_state_incrementar_frenagens`.
 *    - task_inclinacao.c  : `bike_state_set_inclinada`.
 *    - task_assistencia.c : `bike_state_snapshot`, `bike_state_set_assistencia`,
 *                           `bike_state_set_assistencia_solicitada`,
 *                           `bike_state_set_temperatura`.
 *    - task_telemetria.c  : `bike_state_snapshot`.
 *    - main.c             : `bike_state_init`.
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    API pública em include/bike_state.h; ponto de teste em
 *    private_include/bike_state_private.h. Nenhuma fila é usada.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - Nenhuma função deste arquivo pode ser chamada de ISR (uso de mutex com
 *      espera bloqueante).
 *    - Nenhuma função toma outro mutex enquanto mantém `s_mutex`; não existe,
 *      portanto, ordem de aquisição a respeitar nem risco de impasse interno.
 *    - A seção crítica limita-se a cópias e atribuições de campos; nenhuma
 *      chamada bloqueante ou de log ocorre com o mutex tomado.
 * ============================================================================
 */
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bike_state.h"
#include "bike_state_private.h"

/* ---------------------------------------------------------------------------
 * Identificador (TAG) do módulo no sistema de log. Constante; somente leitura.
 * ------------------------------------------------------------------------- */
static const char *TAG = "bike_state";

/* ---------------------------------------------------------------------------
 * Instância única do estado da bicicleta.
 *   Finalidade : valor mais recente de cada grandeza do sistema.
 *   Escrita    : setters e `bike_state_incrementar_frenagens` (tasks Roda,
 *                Freio, Inclinação e Assistência); zerada por `bike_state_init`.
 *   Leitura    : `bike_state_snapshot` (tasks Freio, Assistência e Telemetria).
 *   Proteção   : todo acesso ocorre com `s_mutex` tomado, exceto o `memset`
 *                de `bike_state_init`, executado antes da criação das tasks.
 * ------------------------------------------------------------------------- */
static estado_bicicleta_t s_estado;

/* ---------------------------------------------------------------------------
 * Exclusão mútua (*mutex*) com alocação estática.
 *
 * Justificativa de projeto:
 *   - Mutex, e não semáforo binário: o mutex do FreeRTOS implementa herança
 *     de prioridade, o que limita a inversão de prioridade quando uma task de
 *     baixa prioridade (Telemetria, prioridade 1) retém o recurso pedido por
 *     uma de alta prioridade (Freio, prioridade 4). Um semáforo binário não
 *     oferece esse mecanismo.
 *   - Alocação estática: a memória é reservada em tempo de compilação, aparece
 *     no mapa de memória, a criação não falha por falta de heap e não há
 *     fragmentação. A alternativa dinâmica pode retornar NULL com o heap
 *     esgotado e fragmenta o heap em sistemas de operação prolongada.
 *
 *   `s_mutex_buffer`: área de controle do mutex, manipulada apenas pelo kernel.
 *   `s_mutex`       : handle do mutex. Escrito por `bike_state_init` (criação)
 *                     e `bike_state_deinit` (NULL); lido por `lock`, `unlock` e
 *                     `bike_state_test_get_mutex`. Não há proteção em tempo de
 *                     execução: a correção depende de `bike_state_init` ocorrer
 *                     antes da criação das tasks e de `bike_state_deinit` só
 *                     ser chamada sem outros usuários ativos. NULL indica
 *                     módulo não inicializado.
 * ------------------------------------------------------------------------- */
static StaticSemaphore_t s_mutex_buffer;
static SemaphoreHandle_t s_mutex = NULL;

/* ---------------------------------------------------------------------------
 * Conversão de `BIKE_STATE_TIMEOUT_MS` (20 ms) para *ticks* do FreeRTOS.
 * Origem: `pdMS_TO_TICKS` arredonda para baixo; com o FreeRTOS a 100 Hz o
 * resultado é 2 *ticks*.
 * ------------------------------------------------------------------------- */
#define TIMEOUT_TICKS  pdMS_TO_TICKS(BIKE_STATE_TIMEOUT_MS)

/**
 * @brief Toma a exclusão mútua do estado, com espera limitada por `TIMEOUT_TICKS`.
 *
 * `xSemaphoreTake` tenta obter o mutex; se estiver ocupado, a task chamadora
 * passa ao estado bloqueado (*Blocked*, sem consumo de CPU) até a liberação do
 * mutex ou o fim do prazo. Durante a espera, a herança de prioridade eleva
 * temporariamente a task que detém o mutex à prioridade da task que aguarda
 * (por exemplo, Telemetria, prioridade 1, elevada a 4 enquanto a Task Freio
 * aguarda), de modo que a seção crítica termine rapidamente.
 *
 * @return ESP_OK se o mutex foi tomado (o chamador deve chamar `unlock`);
 *         ESP_ERR_INVALID_STATE se `bike_state_init` não foi chamada;
 *         ESP_ERR_TIMEOUT se o mutex não foi obtido em `BIKE_STATE_TIMEOUT_MS`.
 *
 * @par Contexto de execução
 * Task chamadora de qualquer função da API (exceto init, deinit e o ponto de
 * teste). Bloqueante por até `BIKE_STATE_TIMEOUT_MS` (2 *ticks* a 100 Hz). Não
 * pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (mutex, bike_state.c): lido sem proteção para o teste de NULL e
 *   tomado aqui com timeout de `BIKE_STATE_TIMEOUT_MS`. O mesmo mutex é tomado
 *   por `bike_state_snapshot`, `bike_state_set_velocidade`,
 *   `bike_state_set_freio`, `bike_state_set_assistencia_solicitada`,
 *   `bike_state_set_assistencia`, `bike_state_set_inclinada`,
 *   `bike_state_set_temperatura` e `bike_state_incrementar_frenagens` (todos
 *   via esta função) e, nos testes, diretamente pelo handle de
 *   `bike_state_test_get_mutex`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGE` nos dois caminhos de erro: ausência de inicialização é erro
 * de programação; espera superior a 20 ms indica impasse (*deadlock*) ou task
 * travada e não ocorre em operação normal. Ambos exigem correção, por isso o
 * nível de erro.
 *
 * @par Chamada por
 * bike_state.c: `bike_state_snapshot`, `bike_state_set_velocidade`,
 * `bike_state_set_freio`, `bike_state_set_assistencia_solicitada`,
 * `bike_state_set_assistencia`, `bike_state_set_inclinada`,
 * `bike_state_set_temperatura`, `bike_state_incrementar_frenagens`.
 */
static esp_err_t lock(void) {
    if (s_mutex == NULL) {
        /* ESP_LOGE: erro de programação (inicialização omitida). */
        ESP_LOGE(TAG, "bike_state_init() nao foi chamado");
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_mutex, TIMEOUT_TICKS) != pdTRUE) {
        /* ESP_LOGE: mutex retido por mais de 20 ms indica impasse ou task
         * travada. Em operação normal esta mensagem não deve aparecer. */
        ESP_LOGE(TAG, "timeout ao pegar o mutex (deadlock?)");
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

/**
 * @brief Devolve a exclusão mútua do estado.
 *
 * `xSemaphoreGive` libera o mutex. Somente a task que o tomou pode devolvê-lo
 * (o mutex do FreeRTOS tem dono); por isso a função só é chamada após um
 * `lock` bem-sucedido, na mesma função.
 *
 * @par Contexto de execução
 * Task chamadora, imediatamente após `lock` retornar ESP_OK. Não bloqueia.
 * Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (mutex, bike_state.c): devolvido aqui; tomado em `lock`.
 *
 * @par Efeitos colaterais
 * Pode provocar troca de contexto imediata se uma task de maior prioridade
 * aguardava o mutex; desfaz a herança de prioridade eventualmente aplicada.
 *
 * @par Chamada por
 * bike_state.c: `bike_state_snapshot`, `bike_state_set_velocidade`,
 * `bike_state_set_freio`, `bike_state_set_assistencia_solicitada`,
 * `bike_state_set_assistencia`, `bike_state_set_inclinada`,
 * `bike_state_set_temperatura`, `bike_state_incrementar_frenagens`.
 */
static void unlock(void) {
    xSemaphoreGive(s_mutex);
}

/**
 * @brief Devolve o tempo decorrido desde a partida, em ms (carimbo de tempo).
 *
 * `esp_timer_get_time()` retorna microssegundos desde a partida em 64 bits; a
 * divisão por 1000 converte para ms. O resultado é truncado para 32 bits e,
 * portanto, retorna a zero após 2^32 ms (aproximadamente 49,7 dias).
 *
 * @return Tempo desde a partida, em ms, módulo 2^32.
 *
 * @par Contexto de execução
 * Qualquer task; não bloqueia. Neste módulo é chamada sempre com `s_mutex`
 * tomado.
 *
 * @par Recursos compartilhados
 * Nenhum (leitura do temporizador de alta resolução, segura em qualquer contexto).
 *
 * @par Chamada por
 * bike_state.c: `bike_state_set_velocidade`, `bike_state_set_freio`,
 * `bike_state_set_assistencia_solicitada`, `bike_state_set_assistencia`,
 * `bike_state_set_inclinada`, `bike_state_set_temperatura`,
 * `bike_state_incrementar_frenagens`.
 */
static inline uint32_t agora_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ============================================================================
 *  API pública
 * ========================================================================== */

/**
 * @brief Zera o estado e cria a exclusão mútua estática do módulo.
 *
 * Ordem de operações: (1) recusa a reinicialização se `s_mutex` já existe,
 * preservando o estado atual; (2) zera `s_estado`; (3) cria o mutex sobre
 * `s_mutex_buffer`. `xSemaphoreCreateMutexStatic` usa o buffer fornecido e não
 * depende do heap; a verificação de NULL é defensiva.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se o módulo já estava
 *         inicializado; ESP_FAIL se a criação do mutex retornar NULL.
 *
 * @par Contexto de execução
 * `app_main`, na partida, antes da criação das tasks e da habilitação das
 * interrupções; nos testes, a task do Unity. Não bloqueia. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_estado`: zerado com `memset` sem proteção; correto apenas porque ainda
 *   não existem tasks concorrentes.
 * - `s_mutex` / `s_mutex_buffer`: criados aqui; destruídos por `bike_state_deinit`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGI` na inicialização (evento normal e único, útil para conferir a
 * ordem de partida); `ESP_LOGW` em chamada repetida (não corrompe o estado,
 * mas indica desorganização da inicialização: aviso, não erro); `ESP_LOGE` se
 * o mutex não for criado.
 *
 * @par Chamada por
 * main.c: `app_main` (via `ESP_ERROR_CHECK`, etapa 2 da inicialização, após a
 * criação das filas e antes de `actuators_init`). Testes: test_bike_state.c
 * (`setUp` e casos de ciclo de vida); tasks/test_apps/main/test_fixture.c: `setUp`.
 */
esp_err_t bike_state_init(void) {
    if (s_mutex != NULL) {
        /* ESP_LOGW: a chamada repetida não corrompe o estado, mas indica
         * desorganização na inicialização. Aviso, não erro. */
        ESP_LOGW(TAG, "init chamado mais de uma vez");
        return ESP_ERR_INVALID_STATE;
    }

    memset(&s_estado, 0, sizeof(s_estado));

    /* xSemaphoreCreateMutexStatic: cria o mutex sobre o buffer estático
     * fornecido; não pode falhar por falta de memória. */
    s_mutex = xSemaphoreCreateMutexStatic(&s_mutex_buffer);
    if (s_mutex == NULL) {
        ESP_LOGE(TAG, "falha ao criar mutex");
        return ESP_FAIL;
    }

    // ESP_LOGI: evento normal e raro, útil para verificar a ordem de partida.
    ESP_LOGI(TAG, "inicializado (sizeof estado = %u bytes)",
        (unsigned)sizeof(s_estado));
    return ESP_OK;
}

/**
 * @brief Destrói a exclusão mútua e devolve o módulo ao estado "não inicializado".
 *
 * Após a chamada, `s_mutex` vale NULL e toda função da API retorna
 * ESP_ERR_INVALID_STATE até nova chamada de `bike_state_init`. O conteúdo de
 * `s_estado` não é alterado aqui; é zerado na próxima inicialização.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se o módulo não estava inicializado.
 *
 * @par Contexto de execução
 * Task do Unity (fixtures de teste). Não bloqueia. Não pode ser chamada de
 * ISR. Não deve ser chamada com outras tasks usando a API: o mutex é
 * destruído sem ser tomado.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (mutex, bike_state.c): destruído com `vSemaphoreDelete` e anulado,
 *   sem proteção; também lido por `lock`, `unlock` e `bike_state_test_get_mutex`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGW` quando chamada sem inicialização prévia: a situação é
 * inofensiva, mas indica sequência de chamadas incorreta.
 *
 * @par Chamada por
 * Nenhum chamador no firmware. Testes: test_bike_state.c (`setUp`,
 * `tearDown` e casos de ciclo de vida); tasks/test_apps/main/test_fixture.c:
 * `fixture_desmontar_tudo`; tasks/test_apps/main/test_task_telemetria.c.
 */
esp_err_t bike_state_deinit(void) {
    if (s_mutex == NULL) {
        ESP_LOGW(TAG, "deinit chamado sem init");
        return ESP_ERR_INVALID_STATE;
    }

    vSemaphoreDelete(s_mutex);
    s_mutex = NULL;
    return ESP_OK;
}

/**
 * @brief Devolve o handle de `s_mutex` (ponto de teste; NULL se não inicializado).
 *
 * @return Handle do mutex interno, ou NULL.
 *
 * @par Contexto de execução
 * Task de teste. Não bloqueia.
 *
 * @par Recursos compartilhados
 * - `s_mutex`: lido sem proteção. O chamador que tomar o mutex bloqueia todas
 *   as funções da API e deve devolvê-lo com `xSemaphoreGive`.
 *
 * @par Chamada por
 * test_bike_state.c: casos de teste de timeout do mutex. Declarada em
 * private_include/bike_state_private.h; não usada pelo firmware.
 */
SemaphoreHandle_t bike_state_test_get_mutex(void) {
    return s_mutex;
}

/**
 * @brief Copia o estado completo para `*saida` sob a exclusão mútua.
 *
 * Padrão *snapshot*: a estrutura inteira é copiada de uma só vez com o mutex
 * tomado, e o mutex é liberado em seguida. O chamador processa a cópia fora da
 * seção crítica, o que mantém curto o tempo de retenção e garante que todos os
 * campos lidos pertencem ao mesmo instante (sem leituras parciais).
 *
 * @param saida Destino da cópia; alocado e liberado pelo chamador. Não pode ser NULL.
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_ARG se `saida` for NULL;
 *         ESP_ERR_INVALID_STATE se `bike_state_init` não foi chamada;
 *         ESP_ERR_TIMEOUT se o mutex não foi obtido em `BIKE_STATE_TIMEOUT_MS`.
 *         Em caso de erro, `*saida` não é modificado.
 *
 * @par Contexto de execução
 * Qualquer task. Bloqueante por até `BIKE_STATE_TIMEOUT_MS`. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (mutex, bike_state.c): tomado via `lock`; também tomado por
 *   todos os setters e por `bike_state_incrementar_frenagens`.
 * - `s_estado`: lido integralmente com o mutex tomado.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGE` (via `lock`) em ausência de inicialização ou timeout.
 *
 * @par Chamada por
 * task_freio.c: `avaliar` (contexto: task `task_freio`);
 * task_assistencia.c: `avaliar` (contexto: task `task_assistencia`);
 * task_telemetria.c: `task_telemetria` (contexto: task `task_telemetria`).
 * Também usada nos testes de bike_state e de tasks.
 */
esp_err_t bike_state_snapshot(estado_bicicleta_t *saida) {
    if (saida == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = lock();
    if (err != ESP_OK) {
        return err;
    }
    /* Cópia integral sob o mutex, liberado logo em seguida; o processamento
     * da cópia ocorre fora da seção crítica.
     */
    *saida = s_estado;
    unlock();
    return ESP_OK;
}

/* Todos os setters seguem a mesma sequência:
 *   1) tomar o mutex  2) escrever  3) carimbar o tempo  4) liberar o mutex.
 */

/**
 * @brief Grava a velocidade e a contagem acumulada de pulsos do sensor Hall.
 *
 * @param velocidade_kmh Velocidade em km/h, já validada pela Task Roda; gravada sem verificação de faixa.
 * @param pulsos_total Total de pulsos do sensor Hall desde a partida (odômetro), em pulsos.
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se não inicializado;
 *         ESP_ERR_TIMEOUT se o mutex não foi obtido em `BIKE_STATE_TIMEOUT_MS`.
 *
 * @par Contexto de execução
 * Task `task_roda`. Bloqueante por até `BIKE_STATE_TIMEOUT_MS`. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (mutex, bike_state.c): tomado via `lock`; compartilhado com
 *   `bike_state_snapshot` e os demais setters.
 * - `s_estado`: escreve `velocidade_kmh`, `pulsos_total` e `atualizado_em_ms`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGE` (via `lock`) em erro.
 *
 * @par Chamada por
 * task_roda.c: `task_roda` (contexto: task `task_roda`). Testes:
 * test_bike_state.c; tasks/test_apps/main/test_fixture.c: `setUp`; testes da
 * Roda, do Freio, da Assistência e da Telemetria.
 */
esp_err_t bike_state_set_velocidade(float velocidade_kmh, uint32_t pulsos_total) {
    esp_err_t err = lock();
    if (err != ESP_OK) { return err; }
    s_estado.velocidade_kmh   = velocidade_kmh;
    s_estado.pulsos_total     = pulsos_total;
    s_estado.atualizado_em_ms = agora_ms();
    unlock();
    return ESP_OK;
}

/**
 * @brief Grava, de forma conjunta, o estado do freio e o do carregador regenerativo.
 *
 * Os dois campos são gravados na mesma seção crítica para que nenhum leitor
 * observe uma combinação intermediária. O módulo não impõe relação entre eles
 * (por exemplo, "carregador só com freio"): essa regra pertence à Task Freio.
 *
 * @param freio_acionado true se a manete do freio está acionada.
 * @param carregador_ligado true se o relé do carregador está fechado.
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se não inicializado;
 *         ESP_ERR_TIMEOUT se o mutex não foi obtido em `BIKE_STATE_TIMEOUT_MS`.
 *
 * @par Contexto de execução
 * Task `task_freio`. Bloqueante por até `BIKE_STATE_TIMEOUT_MS`. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (mutex, bike_state.c): tomado via `lock`; compartilhado com
 *   `bike_state_snapshot` e os demais setters.
 * - `s_estado`: escreve `freio_acionado`, `carregador_ligado` e `atualizado_em_ms`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGE` (via `lock`) em erro. Não aciona o relé: apenas registra o
 * estado já aplicado pela Task Freio.
 *
 * @par Chamada por
 * task_freio.c: `avaliar` (contexto: task `task_freio`). Testes:
 * test_bike_state.c; testes da Assistência e da Telemetria.
 */
esp_err_t bike_state_set_freio(bool freio_acionado, bool carregador_ligado) {
    esp_err_t err = lock();
    if (err != ESP_OK) { return err; }
    // Freio e carregador são gravados juntos de forma deliberada (leitura coerente).
    s_estado.freio_acionado    = freio_acionado;
    s_estado.carregador_ligado = carregador_ligado;
    s_estado.atualizado_em_ms  = agora_ms();
    unlock();
    return ESP_OK;
}

/**
 * @brief Grava se o botão de assistência do guidão está pressionado.
 *
 * @param solicitada true enquanto o botão (momentâneo) estiver pressionado.
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se não inicializado;
 *         ESP_ERR_TIMEOUT se o mutex não foi obtido em `BIKE_STATE_TIMEOUT_MS`.
 *
 * @par Contexto de execução
 * Task `task_assistencia`. Bloqueante por até `BIKE_STATE_TIMEOUT_MS`. Não
 * pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (mutex, bike_state.c): tomado via `lock`; compartilhado com
 *   `bike_state_snapshot` e os demais setters.
 * - `s_estado`: escreve `assistencia_solicitada` e `atualizado_em_ms`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGE` (via `lock`) em erro.
 *
 * @par Chamada por
 * task_assistencia.c: `amostrar_botao` e `task_assistencia` (contexto: task
 * `task_assistencia`). Testes: test_bike_state.c; testes da Telemetria.
 */
esp_err_t bike_state_set_assistencia_solicitada(bool solicitada) {
    esp_err_t err = lock();
    if (err != ESP_OK) { return err; }
    s_estado.assistencia_solicitada = solicitada;
    s_estado.atualizado_em_ms       = agora_ms();
    unlock();
    return ESP_OK;
}

/**
 * @brief Grava o estado da assistência e o ciclo de trabalho (*duty*) do motor, saturado em 100 %.
 *
 * @param ativa true se o motor está efetivamente acionado.
 * @param motor_duty_pct Ciclo de trabalho do PWM do motor, em %; valores
 *        acima de 100 são gravados como 100, sem retorno de erro.
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se não inicializado;
 *         ESP_ERR_TIMEOUT se o mutex não foi obtido em `BIKE_STATE_TIMEOUT_MS`.
 *
 * @par Contexto de execução
 * Task `task_assistencia`. Bloqueante por até `BIKE_STATE_TIMEOUT_MS`. Não
 * pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (mutex, bike_state.c): tomado via `lock`; compartilhado com
 *   `bike_state_snapshot` e os demais setters.
 * - `s_estado`: escreve `assistencia_ativa`, `motor_duty_pct` e `atualizado_em_ms`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGE` (via `lock`) em erro. Não altera o PWM: apenas registra o
 * valor já aplicado pela Task Assistência.
 *
 * @par Chamada por
 * task_assistencia.c: `avaliar` e `task_assistencia` (contexto: task
 * `task_assistencia`). Testes: test_bike_state.c; testes da Telemetria.
 */
esp_err_t bike_state_set_assistencia(bool ativa, uint8_t motor_duty_pct) {
    esp_err_t err = lock();
    if (err != ESP_OK) { return err; }
    s_estado.assistencia_ativa = ativa;
    s_estado.motor_duty_pct    = (motor_duty_pct > 100U) ? 100U : motor_duty_pct;
    s_estado.atualizado_em_ms  = agora_ms();
    unlock();
    return ESP_OK;
}

/**
 * @brief Grava o estado de inclinação perigosa já filtrado (após *debounce*).
 *
 * @param inclinada true se o sensor de inclinação indica inclinação perigosa.
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se não inicializado;
 *         ESP_ERR_TIMEOUT se o mutex não foi obtido em `BIKE_STATE_TIMEOUT_MS`.
 *
 * @par Contexto de execução
 * Task `task_inclinacao`. Bloqueante por até `BIKE_STATE_TIMEOUT_MS`. Não
 * pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (mutex, bike_state.c): tomado via `lock`; compartilhado com
 *   `bike_state_snapshot` e os demais setters.
 * - `s_estado`: escreve `inclinada` e `atualizado_em_ms`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGE` (via `lock`) em erro.
 *
 * @par Chamada por
 * task_inclinacao.c: `task_inclinacao` (contexto: task `task_inclinacao`).
 * Testes: test_bike_state.c; testes da Assistência e da Telemetria.
 */
esp_err_t bike_state_set_inclinada(bool inclinada) {
    esp_err_t err = lock();
    if (err != ESP_OK) { return err; }
    s_estado.inclinada        = inclinada;
    s_estado.atualizado_em_ms = agora_ms();
    unlock();
    return ESP_OK;
}

/**
 * @brief Valida e grava a temperatura medida, em °C.
 *
 * A validação ocorre antes da tomada do mutex: o valor é rejeitado se for NaN,
 * infinito ou estiver fora de [`TEMPERATURA_MIN_C`, `TEMPERATURA_MAX_C`]
 * (limites inclusivos). `isnan` é verificado primeiro porque toda comparação
 * com NaN resulta falsa, e um NaN passaria pelo teste de faixa como válido;
 * `isinf` cobre +/- infinito (por exemplo, divisão por zero na conversão do
 * ADC).
 *
 * @param temperatura_c Temperatura em °C, convertida pelo componente `sensors`.
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_ARG se o valor for inválido (o
 *         estado não é alterado e o mutex não é tomado); ESP_ERR_INVALID_STATE
 *         se não inicializado; ESP_ERR_TIMEOUT se o mutex não foi obtido em
 *         `BIKE_STATE_TIMEOUT_MS`.
 *
 * @par Contexto de execução
 * Task `task_assistencia` (leitura de temperatura a cada 1 s). Bloqueante por
 * até `BIKE_STATE_TIMEOUT_MS`. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (mutex, bike_state.c): tomado via `lock` somente para valores
 *   válidos; compartilhado com `bike_state_snapshot` e os demais setters.
 * - `s_estado`: escreve `temperatura_c` e `atualizado_em_ms`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGE` (via `lock`) em erro de mutex. A rejeição por valor inválido
 * não gera log aqui; o tratamento cabe ao chamador.
 *
 * @par Chamada por
 * task_assistencia.c: `amostrar_temperatura` (contexto: task
 * `task_assistencia`). Testes: test_bike_state.c; testes da Telemetria.
 */
esp_err_t bike_state_set_temperatura(float temperatura_c) {
    /* isnan() primeiro: com NaN, todas as comparações de faixa resultam falsas
     * e o valor seria aceito. isinf() cobre +/- infinito (por exemplo, divisão
     * por zero na conversão do ADC). */
    if (isnan(temperatura_c) || isinf(temperatura_c) ||
        temperatura_c < TEMPERATURA_MIN_C || temperatura_c > TEMPERATURA_MAX_C) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = lock();
    if (err != ESP_OK) { return err; }
    s_estado.temperatura_c    = temperatura_c;
    s_estado.atualizado_em_ms = agora_ms();
    unlock();
    return ESP_OK;
}

/**
 * @brief Incrementa em uma unidade o contador de frenagens.
 *
 * A operação de leitura, soma e escrita ocorre inteiramente com o mutex
 * tomado; incrementos concorrentes de tasks distintas, portanto, não se perdem.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se não inicializado;
 *         ESP_ERR_TIMEOUT se o mutex não foi obtido em `BIKE_STATE_TIMEOUT_MS`.
 *
 * @par Contexto de execução
 * Task `task_freio`, na transição de freio solto para acionado. Bloqueante
 * por até `BIKE_STATE_TIMEOUT_MS`. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (mutex, bike_state.c): tomado via `lock`; compartilhado com
 *   `bike_state_snapshot` e os setters.
 * - `s_estado`: escreve `contador_frenagens` (sem saturação: `uint32_t`
 *   retorna a zero após 2^32 incrementos) e `atualizado_em_ms`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGE` (via `lock`) em erro.
 *
 * @par Chamada por
 * task_freio.c: `avaliar` (contexto: task `task_freio`). Testes:
 * test_bike_state.c; testes da Telemetria.
 */
esp_err_t bike_state_incrementar_frenagens(void) {
    esp_err_t err = lock();
    if (err != ESP_OK) {return err; }
    s_estado.contador_frenagens++;
    s_estado.atualizado_em_ms = agora_ms();
    unlock();
    return ESP_OK;
}