/*
 * ============================================================================
 *  sensors_irq.c  -  ISRs do freio, do botão de assistência e do Hall, e API
 *                    usada pelas tasks
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Único arquivo do firmware que configura os pinos e as interrupções do
 *    freio, do botão e do Hall. As ISRs apenas sinalizam: enviam um evento à
 *    fila (*queue*) do consumidor (freio, botão) ou incrementam um contador
 *    (Hall). A justificativa dessa restrição está em sensors_irq.h.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    - ISR `isr_entrada_digital`: freio e botão (qualquer borda).
 *    - ISR `isr_hall`: Hall (borda configurada no menuconfig).
 *    Ambas executam no serviço de ISR por pino do driver GPIO, instalado
 *    com flag 0 (ISR fora da IRAM). As demais funções executam no contexto
 *    da task chamadora.
 *
 *  RECURSOS COMPARTILHADOS
 *  +------------------------+--------------------+--------------------------------+---------------------------------+-------------------------------+
 *  | Recurso                | Tipo               | Quem escreve                   | Quem lê                         | Proteção                      |
 *  +------------------------+--------------------+--------------------------------+---------------------------------+-------------------------------+
 *  | `s_hall_pulsos`        | `uint32_t` static  | `isr_hall` (incrementa),       | `sensors_hall_pulsos_coletar`   | seção crítica `s_mux`         |
 *  |                        |                    | `sensors_irq_init` e `..._     |                                 | (`portMUX`; variante _ISR     |
 *  |                        |                    | coletar` (zeram)               |                                 | na ISR)                       |
 *  | `s_perdidos`           | `uint32_t` static  | `isr_entrada_digital`,         | `sensors_eventos_perdidos_      | seção crítica `s_mux`         |
 *  |                        |                    | `sensors_irq_init` (zera)      | obter`                          |                               |
 *  | `s_inicializado`       | `bool` static      | `sensors_irq_init`,            | `irq_inicializado`              | seção crítica `s_mux`         |
 *  |                        |                    | `sensors_irq_deinit`           |                                 |                               |
 *  | `s_freio`, `s_botao`   | `entrada_t` static | `sensors_irq_init`/`deinit`    | `isr_entrada_digital` (via arg) | escritor único por campo e    |
 *  | (`ultimo_us`, `fila`)  |                    | (interrupção desarmada); ISR   |                                 | por fase (ver comentário)     |
 *  |                        |                    | (`ultimo_us`)                  |                                 |                               |
 *  | `s_hall_ultimo_us`     | `int64_t` static   | `sensors_irq_init`, `isr_hall` | `isr_hall`                      | escritor único por fase       |
 *  | `s_isr_service_pronto` | `bool` static      | `sensors_irq_init`             | `sensors_irq_init`              | nenhuma (somente na partida)  |
 *  | fila do freio          | `QueueHandle_t`    | `isr_entrada_digital`          | Task Freio                      | primitiva do FreeRTOS         |
 *  | fila do botão          | `QueueHandle_t`    | `isr_entrada_digital`          | Task Assistência                | primitiva do FreeRTOS         |
 *  +------------------------+--------------------+--------------------------------+---------------------------------+-------------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    API pública em include/sensors_irq.h; constantes internas em
 *    private_include/sensors_private.h. Usa `sensors_nivel_para_ativo`
 *    (sensors.c). Chamadores em produção (obtidos por busca):
 *      - main.c             : `sensors_irq_init`, `sensors_eventos_perdidos_obter`.
 *      - task_freio.c       : `sensors_freio_acionado`.
 *      - task_assistencia.c : `sensors_botao_pressionado`.
 *      - task_roda.c        : `sensors_hall_pulsos_coletar`.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - As ISRs não bloqueiam, não registram log e mantêm seções críticas de
 *      uma única operação.
 *    - As funções da API não podem ser chamadas de ISR.
 *    - `sensors_irq_init` e `sensors_irq_deinit` não podem executar de forma
 *      concorrente entre si.
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "sensors.h"
#include "sensors_irq.h"
#include "sensors_private.h"

/* ---------------------------------------------------------------------------
 * Identificador (TAG) do módulo no sistema de log. Constante; somente
 * leitura. Usado também pelos testes em `esp_log_level_set("sensors_irq", ...)`.
 *
 * Níveis de log (justificativa):
 *   ESP_LOGI : init (evento raro, marco da partida).
 *   ESP_LOGW : init duplo ou deinit sem init (uso indevido, inofensivo).
 *   ESP_LOGE : falha do driver de GPIO (configuração, serviço de ISR).
 *   Nenhum log dentro das ISRs: a formatação é lenta e usa travas.
 * ------------------------------------------------------------------------- */
static const char *TAG = "sensors_irq";

/* ---------------------------------------------------------------------------
 * Verificação de pinos repetidos entre os sensores, em tempo de compilação.
 *
 * Justificativa de projeto: `_Static_assert` é avaliado pelo compilador, sem
 * custo em tempo de execução, e revela um erro de menuconfig antes da
 * gravação na placa. A macro gera uma asserção por par de pinos: os três
 * sensores por interrupção entre si e cada um deles contra a inclinação e o
 * sensor de temperatura (o par inclinação x temperatura é verificado em
 * sensors.c; os atuadores, em main.c).
 * ------------------------------------------------------------------------- */
#define PINOS_DIFERENTES(a, b) \
    _Static_assert((a) != (b), "GPIOs repetidos: " #a " e " #b)
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_FREIO,       CONFIG_BIKE_GPIO_BOTAO_ASSIST);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_FREIO,       CONFIG_BIKE_GPIO_HALL);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_BOTAO_ASSIST, CONFIG_BIKE_GPIO_HALL);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_FREIO,       CONFIG_BIKE_GPIO_INCLINACAO);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_BOTAO_ASSIST, CONFIG_BIKE_GPIO_INCLINACAO);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_HALL,        CONFIG_BIKE_GPIO_INCLINACAO);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_FREIO,       CONFIG_BIKE_GPIO_NTC_ADC);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_BOTAO_ASSIST, CONFIG_BIKE_GPIO_NTC_ADC);
PINOS_DIFERENTES(CONFIG_BIKE_GPIO_HALL,        CONFIG_BIKE_GPIO_NTC_ADC);

/* ---------------------------------------------------------------------------
 * Estado de uma entrada digital com evento (freio ou botão). Um ponteiro
 * para a instância é passado como `arg` à ISR, que assim serve às duas
 * entradas.
 *   `pino`, `ativo_alto`, `janela_us`, `tipo`: constantes após a
 *       inicialização estática.
 *   `ultimo_us`: instante da última borda aceita (us; -1 = nenhuma). Escrito
 *       somente pela ISR e por `sensors_irq_init` (com a interrupção ainda
 *       desarmada); lido somente pela ISR. Com um único contexto escritor em
 *       cada fase, não há trava. Um `int64_t` não é atômico em CPU de 32
 *       bits, mas nenhum outro contexto o lê durante a escrita.
 *   `fila`: fila de destino dos eventos. Escrita por `sensors_irq_init`
 *       (antes de armar a interrupção) e por `sensors_irq_deinit` e pelo
 *       caminho de falha do init (após desarmar); lida pela ISR.
 * ------------------------------------------------------------------------- */
typedef struct {
    gpio_num_t         pino;
    bool               ativo_alto;
    int64_t            janela_us;
    int64_t            ultimo_us;
    sensors_evt_tipo_t tipo;
    QueueHandle_t fila;
} entrada_t;

/* Instâncias do freio e do botão (descrição dos campos e da proteção acima). */
static entrada_t s_freio = { .pino = SENS_PIN_FREIO, .ativo_alto = SENS_FREIO_ATIVO_ALTO,
                             .janela_us = SENS_FREIO_JANELA_US, .ultimo_us = -1,
                             .tipo = SENSORS_EVT_FREIO, .fila = NULL };
static entrada_t s_botao = { .pino = SENS_PIN_BOTAO, .ativo_alto = SENS_BOTAO_ATIVO_ALTO,
                             .janela_us = SENS_BOTAO_JANELA_US, .ultimo_us = -1,
                             .tipo = SENSORS_EVT_BOTAO, .fila = NULL };

/* ---------------------------------------------------------------------------
 * Hall: instante do último pulso aceito (us; -1 = nenhum), usado apenas pela
 * janela anti-ressalto. Escrito por `sensors_irq_init` (interrupção
 * desarmada) e por `isr_hall`; lido por `isr_hall`. Mesma regra de escritor
 * único de `entrada_t::ultimo_us`.
 * ------------------------------------------------------------------------- */
static int64_t s_hall_ultimo_us = -1;

/* ---------------------------------------------------------------------------
 * Seção crítica (`portMUX`) para os dados compartilhados entre ISR e tasks.
 *
 * Justificativa de projeto: exclusão mútua (*mutex*) não é utilizável aqui,
 * pois a ISR não pode bloquear. `portMUX_TYPE` é um *spinlock*:
 *   - na task : portENTER_CRITICAL(&mux) / portEXIT_CRITICAL(&mux);
 *   - na ISR  : portENTER_CRITICAL_ISR(&mux) / portEXIT_CRITICAL_ISR(&mux).
 * A seção crítica desabilita as interrupções no núcleo atual e exclui o
 * outro núcleo. Deve ser curtíssima: sem log e sem chamada que bloqueie.
 * Sem a trava, `contador++` na ISR e "ler e zerar" na task perderiam
 * contagens, pois ler-somar-gravar não é uma operação atômica.
 *
 *   `s_mux`               : protege `s_hall_pulsos`, `s_perdidos` e
 *                           `s_inicializado`.
 *   `s_hall_pulsos`       : pulsos do Hall desde a última coleta.
 *                           Incrementado por `isr_hall`; lido e zerado por
 *                           `sensors_hall_pulsos_coletar`; zerado por
 *                           `sensors_irq_init`.
 *   `s_perdidos`          : total de eventos descartados por fila cheia.
 *                           Incrementado por `isr_entrada_digital`; zerado
 *                           por `sensors_irq_init`; lido por
 *                           `sensors_eventos_perdidos_obter`.
 *   `s_inicializado`      : true entre `sensors_irq_init` e
 *                           `sensors_irq_deinit`. Lido por `irq_inicializado`.
 *   `s_isr_service_pronto`: true após a instalação (ou detecção) do serviço
 *                           de ISR por pino. Escrito e lido apenas por
 *                           `sensors_irq_init`, sem trava (chamada única na
 *                           partida, sem concorrência). Não é zerado no
 *                           deinit, pois o serviço não é desinstalado.
 * ------------------------------------------------------------------------- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_hall_pulsos = 0;
static uint32_t s_perdidos    = 0;
static bool     s_inicializado = false;
static bool s_isr_service_pronto = false;

/**
 * @brief Informa se `sensors_irq_init` já foi executada com sucesso.
 *
 * @return true se o módulo está inicializado; false caso contrário.
 *
 * @par Contexto de execução
 * Task chamadora das funções da API. Não bloqueia. Não deve ser chamada de
 * ISR (usa `portENTER_CRITICAL`, e não a variante `_ISR`).
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a leitura de `s_inicializado`, escrito por
 *   `sensors_irq_init` e `sensors_irq_deinit`.
 *
 * @par Chamada por
 * sensors_irq.c: `sensors_irq_init`, `sensors_irq_deinit`,
 * `sensors_freio_acionado`, `sensors_botao_pressionado`,
 * `sensors_hall_pulsos_coletar`, `sensors_eventos_perdidos_obter`.
 */
static bool irq_inicializado(void) {
    portENTER_CRITICAL(&s_mux);
    const bool v = s_inicializado;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

/* ============================================================================
 *  Lógica pura
 * ========================================================================== */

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
 * @param janela_us Janela anti-ressalto, em us.
 * @return true se a borda deve ser aceita.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 *
 * @par Chamada por
 * sensors_irq.c: `isr_entrada_digital`, `isr_hall` (contexto: ISR). Testes:
 * test_sensors_irq.c (casos "janela: ...", grupo `[logica]`).
 */
bool sensors_janela_aceita(int64_t ultimo_us, int64_t agora_us, int64_t janela_us) {
    if (ultimo_us < 0) {
        return true;    /* nenhuma borda aceita anteriormente */
    }
    return (agora_us - ultimo_us) >= janela_us;
}

/* ============================================================================
 *  ISRs (contexto de interrupção: curtas, sem bloqueio, sem log)
 *  Observação: como o serviço de ISR é instalado com flag 0, estas funções
 *  não precisam de IRAM_ATTR; com ESP_INTR_FLAG_IRAM precisariam (assim como
 *  todas as funções que elas chamam).
 * ========================================================================== */

/**
 * @brief ISR do freio e do botão: filtra a borda pela janela e envia um evento à fila da entrada.
 *
 * Ordem de operações: (1) lê o relógio (`esp_timer_get_time`, seguro em
 * ISR); (2) descarta a borda se estiver dentro da janela anti-ressalto;
 * (3) registra o instante aceito; (4) monta o evento com o nível atual do
 * pino (informativo); (5) envia com `xQueueSendFromISR`, que copia o evento
 * sem bloquear; com a fila cheia, conta o descarte em `s_perdidos`;
 * (6) solicita troca de contexto ao sair (`portYIELD_FROM_ISR`) se o envio
 * despertou uma task de prioridade maior que a interrompida, para que a Task
 * Freio (prioridade 4) execute imediatamente, sem aguardar o próximo *tick*.
 *
 * @param arg Ponteiro para `s_freio` ou `s_botao` (registrado em `gpio_isr_handler_add`);
 *            pertence a este arquivo.
 *
 * @par Contexto de execução
 * ISR (serviço de ISR por pino do driver GPIO), em qualquer borda do pino.
 * Não bloqueia.
 *
 * @par Recursos compartilhados
 * - `entrada_t::ultimo_us`: lido e escrito (escritor único nesta fase).
 * - fila do freio (consumidor: Task Freio) ou do botão (consumidor: Task
 *   Assistência): produtor.
 * - `s_mux` (`portMUX`, variante `_ISR`): protege o incremento de
 *   `s_perdidos`, lido por `sensors_eventos_perdidos_obter`.
 *
 * @par Efeitos colaterais
 * Leitura do GPIO; possível troca de contexto na saída da ISR. Nenhum log.
 *
 * @par Chamada por
 * Serviço de ISR do driver GPIO (registrada em `sensors_irq_init` para
 * `SENS_PIN_FREIO` e `SENS_PIN_BOTAO`).
 */
static void isr_entrada_digital(void *arg) {
    entrada_t *e = (entrada_t *)arg;
    const int64_t agora = esp_timer_get_time();   /* seguro em ISR */

    if (!sensors_janela_aceita(e->ultimo_us, agora, e->janela_us)) {
        return;                                    /* ressalto de contato: ignorado */
    }
    e->ultimo_us = agora;

    const sensors_evt_t evt = {
        .tipo         = e->tipo,
        .t_us         = agora,
        .ativo_na_isr = sensors_nivel_para_ativo(gpio_get_level(e->pino), e->ativo_alto),
    };

    /* xQueueSendFromISR: copia o evento para a fila SEM bloquear.
     * `acordou` passa a pdTRUE se o envio despertou uma task de prioridade
     * MAIOR que a interrompida; nesse caso solicita-se a troca de contexto ao
     * sair da ISR (portYIELD_FROM_ISR), para a Task Freio (prioridade 4)
     * executar imediatamente em vez de aguardar o próximo tick. Com a fila
     * cheia, a função devolve erro IMEDIATAMENTE (a variante comum xQueueSend
     * aguardaria, o que é proibido em ISR). */
    BaseType_t acordou = pdFALSE;
    if (xQueueSendFromISR(e->fila, &evt, &acordou) != pdTRUE) {
        portENTER_CRITICAL_ISR(&s_mux);
        s_perdidos++;                              /* contabiliza e segue: sem log */
        portEXIT_CRITICAL_ISR(&s_mux);
    }
    portYIELD_FROM_ISR(acordou);
}

/**
 * @brief ISR do Hall: filtra o pulso pela janela e incrementa o contador de pulsos.
 *
 * @param arg Não utilizado (NULL).
 *
 * @par Contexto de execução
 * ISR (serviço de ISR por pino do driver GPIO), na borda configurada por
 * `CONFIG_BIKE_HALL_BORDA_DESCIDA`. Não bloqueia.
 *
 * @par Recursos compartilhados
 * - `s_hall_ultimo_us`: lido e escrito (escritor único nesta fase).
 * - `s_mux` (`portMUX`, variante `_ISR`): protege o incremento de
 *   `s_hall_pulsos`, lido e zerado por `sensors_hall_pulsos_coletar`
 *   (Task Roda).
 *
 * @par Efeitos colaterais
 * Nenhum log.
 *
 * @par Chamada por
 * Serviço de ISR do driver GPIO (registrada em `sensors_irq_init` para
 * `SENS_PIN_HALL`).
 */
static void isr_hall(void *arg) {
    (void)arg;
    const int64_t agora = esp_timer_get_time();
    if (!sensors_janela_aceita(s_hall_ultimo_us, agora, SENS_HALL_JANELA_US)) {
        return;
    }
    s_hall_ultimo_us = agora;

    portENTER_CRITICAL_ISR(&s_mux);
    s_hall_pulsos++;
    portEXIT_CRITICAL_ISR(&s_mux);
}

/* ============================================================================
 *  Driver
 * ========================================================================== */

/**
 * @brief Configura um GPIO como entrada, com a interrupção ainda desarmada.
 *
 * @param pino GPIO a configurar.
 * @param pullup true para habilitar o pull-up interno (sem efeito nos GPIO 34 a 39).
 * @return ESP_OK; ou o erro de `gpio_config` (por exemplo, ESP_ERR_INVALID_ARG para pino inválido).
 *
 * @par Contexto de execução
 * Task chamadora de `sensors_irq_init`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Nenhuma variável `static`. Escreve a configuração do GPIO indicado.
 *
 * @par Chamada por
 * sensors_irq.c: `sensors_irq_init` (freio, botão e Hall).
 */
static esp_err_t configurar_entrada(gpio_num_t pino, bool pullup) {
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pino,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = pullup ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,   /* ainda DESARMADA: ver ordem no init */
    };
    return gpio_config(&cfg);
}

/**
 * @brief Desarma a interrupção e remove o handler dos pinos do freio, do botão e do Hall.
 *
 * Os erros são ignorados deliberadamente: no caminho de falha do init, o
 * handler de um pino pode ainda não ter sido registrado.
 *
 * @par Contexto de execução
 * Task chamadora de `sensors_irq_init` (caminho de falha) ou de
 * `sensors_irq_deinit`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Nenhuma variável `static`. Altera a configuração de interrupção dos três
 * GPIO e o registro de handlers do serviço de ISR.
 *
 * @par Chamada por
 * sensors_irq.c: `sensors_irq_init` (rótulo `falha`), `sensors_irq_deinit`.
 */
static void desarmar_tudo(void) {
    const gpio_num_t pinos[] = { SENS_PIN_FREIO, SENS_PIN_BOTAO, SENS_PIN_HALL };
    for (unsigned i = 0; i < sizeof(pinos) / sizeof(pinos[0]); i++) {
        (void)gpio_set_intr_type(pinos[i], GPIO_INTR_DISABLE);
        (void)gpio_isr_handler_remove(pinos[i]);   /* erro ignorado: o handler pode não existir */
    }
}

/**
 * @brief Configura os pinos do freio, do botão e do Hall, registra as ISRs e arma as interrupções.
 *
 * Ordem de operações (a ordem é obrigatória):
 *   (0) estado limpo antes que qualquer ISR possa disparar: filas, instantes
 *       das últimas bordas e, sob `s_mux`, contadores zerados;
 *   (1) pinos como entrada, com a interrupção desarmada;
 *   (2) serviço de ISR por pino (compartilhado: ESP_ERR_INVALID_STATE do
 *       ESP-IDF indica que outro módulo já o instalou e é tratado como
 *       sucesso);
 *   (3) registro dos handlers, cada um com o seu `arg`;
 *   (4) somente então as interrupções são armadas: armar antes permitiria
 *       que uma borda chegasse a uma ISR sem fila;
 *   (5) marcação de `s_inicializado`.
 * Em qualquer falha, o caminho `falha` desarma os pinos, remove os handlers
 * e esquece as filas.
 *
 * @param fila_freio Fila dos eventos do freio (consumidor: Task Freio); itens de
 *                   `SENSORS_EVT_ITEM_SIZE` bytes; pertence ao chamador.
 * @param fila_botao Fila dos eventos do botão (consumidor: Task Assistência); mesmos requisitos.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se qualquer fila for NULL; ESP_ERR_INVALID_STATE se já
 *         inicializado; ESP_ERR_NO_MEM ou ESP_ERR_NOT_FOUND (sem interrupção livre) na instalação
 *         do serviço; ou outro erro do driver GPIO.
 *
 * @par Contexto de execução
 * `app_main` (passo 5 da partida, após a criação das filas e `sensors_init`,
 * antes das tasks) ou fixture de teste. Não bloqueia. Não pode ser chamada
 * de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): tomado para zerar `s_hall_pulsos` e `s_perdidos`
 *   e para marcar `s_inicializado`.
 * - `s_freio`, `s_botao`, `s_hall_ultimo_us`: escritos com as interrupções
 *   desarmadas.
 * - `s_isr_service_pronto`: lido e escrito (sem trava; chamada única).
 * - filas do freio e do botão: registradas como destino das ISRs.
 *
 * @par Efeitos colaterais
 * Configuração de GPIO e do serviço de ISR. `ESP_LOGW` em init duplo;
 * `ESP_LOGE` em falha de driver; `ESP_LOGI` com pinos e janelas em sucesso.
 *
 * @par Chamada por
 * main.c: `app_main`. Testes: test_sensors_irq.c (grupo `[irq]` e `[lab]`);
 * test_fixture.c do tasks (`setUp`).
 */
esp_err_t sensors_irq_init(QueueHandle_t fila_freio, QueueHandle_t fila_botao) {
    ESP_RETURN_ON_FALSE(fila_freio != NULL && fila_botao != NULL, ESP_ERR_INVALID_ARG, TAG, "fila nula");
    if (irq_inicializado()) {
        ESP_LOGW(TAG, "init chamado mais de uma vez");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t ret = ESP_OK;

    /* Estado limpo ANTES de qualquer ISR poder disparar. */
    s_freio.fila = fila_freio;
    s_botao.fila = fila_botao;
    s_freio.ultimo_us = -1;
    s_botao.ultimo_us = -1;
    s_hall_ultimo_us  = -1;
    portENTER_CRITICAL(&s_mux);
    s_hall_pulsos = 0;
    s_perdidos    = 0;
    portEXIT_CRITICAL(&s_mux);

    /* 1) Pinos como entrada, interrupção ainda desarmada. */
    ESP_GOTO_ON_ERROR(configurar_entrada(SENS_PIN_FREIO, SENS_FREIO_PULLUP), falha, TAG, "gpio_config freio");
    ESP_GOTO_ON_ERROR(configurar_entrada(SENS_PIN_BOTAO, SENS_BOTAO_PULLUP), falha, TAG, "gpio_config botao");
    ESP_GOTO_ON_ERROR(configurar_entrada(SENS_PIN_HALL,  SENS_HALL_PULLUP),  falha, TAG, "gpio_config hall");

    /* 2) Serviço de ISR por pino. É COMPARTILHADO: se outro módulo já o
     * instalou, o ESP-IDF devolve ESP_ERR_INVALID_STATE, tratado aqui como
     * sucesso. Pode falhar com ESP_ERR_NO_MEM ou ESP_ERR_NOT_FOUND (sem
     * interrupção livre). Flag 0: ver a observação sobre IRAM acima. */
    if (!s_isr_service_pronto) {
        const esp_err_t srv = gpio_install_isr_service(0);
        if (srv != ESP_OK && srv != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "gpio_install_isr_service falhou: %s", esp_err_to_name(srv));
            ret = srv;
            goto falha;
        }
        s_isr_service_pronto = true;
    }

    /* 3) Registra os handlers. Cada pino recebe o seu `arg` (estrutura da entrada). */
    ESP_GOTO_ON_ERROR(gpio_isr_handler_add(SENS_PIN_FREIO, isr_entrada_digital, &s_freio), falha, TAG, "handler freio");
    ESP_GOTO_ON_ERROR(gpio_isr_handler_add(SENS_PIN_BOTAO, isr_entrada_digital, &s_botao), falha, TAG, "handler botao");
    ESP_GOTO_ON_ERROR(gpio_isr_handler_add(SENS_PIN_HALL,  isr_hall, NULL),                falha, TAG, "handler hall");

    /* 4) SOMENTE AGORA as interrupções são armadas: filas, contadores e
     * handlers já existem. Armar antes permitiria que uma borda chegasse a
     * uma ISR sem fila. */
    ESP_GOTO_ON_ERROR(gpio_set_intr_type(SENS_PIN_FREIO, GPIO_INTR_ANYEDGE), falha, TAG, "armar freio");
    ESP_GOTO_ON_ERROR(gpio_set_intr_type(SENS_PIN_BOTAO, GPIO_INTR_ANYEDGE), falha, TAG, "armar botao");
    ESP_GOTO_ON_ERROR(gpio_set_intr_type(SENS_PIN_HALL,  SENS_HALL_INTR),     falha, TAG, "armar hall");

    portENTER_CRITICAL(&s_mux);
    s_inicializado = true;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "inicializado: freio=GPIO%d botao=GPIO%d hall=GPIO%d (janelas %d/%d/%d ms)",
        (int)SENS_PIN_FREIO, (int)SENS_PIN_BOTAO, (int)SENS_PIN_HALL,
        CONFIG_BIKE_FREIO_DEBOUNCE_MS, CONFIG_BIKE_BOTAO_DEBOUNCE_MS, CONFIG_BIKE_HALL_DEBOUNCE_MS);
    return ESP_OK;

falha:
    desarmar_tudo();
    s_freio.fila = NULL;
    s_botao.fila = NULL;
    return ret;
}

/**
 * @brief Desarma as interrupções, remove as ISRs e esquece as filas, preservando o serviço de ISR compartilhado.
 *
 * Ordem de operações: (1) marca o módulo como não inicializado; (2) desarma
 * e remove os handlers; (3) somente então esquece as filas. Uma ISR que
 * disparasse após o esquecimento das filas usaria uma fila inexistente.
 * `gpio_uninstall_isr_service` não é chamado, pois o serviço pode estar em
 * uso por outros módulos. As filas não são removidas: pertencem ao chamador,
 * que pode removê-las após o retorno.
 *
 * @return ESP_OK; ESP_ERR_INVALID_STATE se não inicializado.
 *
 * @par Contexto de execução
 * Task chamadora (fixtures de teste; o firmware não a chama). Não bloqueia.
 * Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): tomado em `irq_inicializado` e para escrever
 *   `s_inicializado = false`.
 * - `s_freio.fila`, `s_botao.fila`: zerados após o desarme.
 *
 * @par Efeitos colaterais
 * Configuração de interrupção dos três GPIO. `ESP_LOGW` em deinit sem init.
 *
 * @par Chamada por
 * Testes: test_sensors_irq.c (`irq_teste_encerrar` e grupo `[irq]`);
 * test_fixture.c do tasks (`fixture_desmontar_tudo`).
 */
esp_err_t sensors_irq_deinit(void) {
    if (!irq_inicializado()) {
        ESP_LOGW(TAG, "deinit chamado sem init");
        return ESP_ERR_INVALID_STATE;
    }
    portENTER_CRITICAL(&s_mux);
    s_inicializado = false;
    portEXIT_CRITICAL(&s_mux);

    /* Desarma e remove os handlers ANTES de esquecer as filas: uma ISR que
     * disparasse depois usaria uma fila inexistente. */
    desarmar_tudo();
    s_freio.fila = NULL;
    s_botao.fila = NULL;
    /* gpio_uninstall_isr_service NÃO é chamado: o serviço é compartilhado. */
    return ESP_OK;
}

/**
 * @brief Lê o nível real do pino do freio, aplicando a polaridade configurada.
 *
 * Deve ser usada após o evento da ISR e a espera da janela anti-ressalto:
 * o nível capturado na ISR (`ativo_na_isr`) pode ter sido lido durante o
 * ressalto.
 *
 * @param acionado Destino do resultado (pertence ao chamador): true se acionado.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `acionado` for NULL; ESP_ERR_INVALID_STATE sem init.
 *
 * @par Contexto de execução
 * Task Freio. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): tomado em `irq_inicializado`.
 * - GPIO do freio (somente leitura).
 *
 * @par Efeitos colaterais
 * `ESP_LOGE` (via `ESP_RETURN_ON_FALSE`) em ponteiro nulo ou uso sem init.
 *
 * @par Chamada por
 * task_freio.c: `avaliar` (contexto: task `task_freio`). Testes:
 * test_sensors_irq.c (grupos `[irq]` e `[lab]`).
 */
esp_err_t sensors_freio_acionado(bool *acionado) {
    ESP_RETURN_ON_FALSE(acionado != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(irq_inicializado(), ESP_ERR_INVALID_STATE, TAG, "sensors_irq_init() nao foi chamado");
    *acionado = sensors_nivel_para_ativo(gpio_get_level(SENS_PIN_FREIO), SENS_FREIO_ATIVO_ALTO);
    return ESP_OK;
}

/**
 * @brief Lê o nível real do pino do botão de assistência, aplicando a polaridade configurada.
 *
 * @param pressionado Destino do resultado (pertence ao chamador): true se pressionado.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `pressionado` for NULL; ESP_ERR_INVALID_STATE sem init.
 *
 * @par Contexto de execução
 * Task Assistência (a cada ciclo). Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): tomado em `irq_inicializado`.
 * - GPIO do botão (somente leitura).
 *
 * @par Efeitos colaterais
 * `ESP_LOGE` (via `ESP_RETURN_ON_FALSE`) em ponteiro nulo ou uso sem init.
 *
 * @par Chamada por
 * task_assistencia.c: `amostrar_botao` (contexto: task `task_assistencia`).
 * Testes: test_sensors_irq.c (grupo `[irq]`).
 */
esp_err_t sensors_botao_pressionado(bool *pressionado) {
    ESP_RETURN_ON_FALSE(pressionado != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(irq_inicializado(), ESP_ERR_INVALID_STATE, TAG, "sensors_irq_init() nao foi chamado");
    *pressionado = sensors_nivel_para_ativo(gpio_get_level(SENS_PIN_BOTAO), SENS_BOTAO_ATIVO_ALTO);
    return ESP_OK;
}

/**
 * @brief Devolve os pulsos do Hall acumulados desde a última coleta e zera o contador.
 *
 * Leitura e zeramento ocorrem na mesma seção crítica: se fossem dois passos,
 * um pulso que chegasse entre eles seria zerado sem jamais ser contado.
 *
 * @param pulsos Destino do resultado (pertence ao chamador).
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `pulsos` for NULL; ESP_ERR_INVALID_STATE sem init.
 *
 * @par Contexto de execução
 * Task Roda (a cada `RODA_PERIODO_MS` = 500 ms). Não bloqueia. Não pode ser
 * chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): tomado em `irq_inicializado` e para ler e zerar
 *   `s_hall_pulsos`, incrementado por `isr_hall`.
 *
 * @par Efeitos colaterais
 * `ESP_LOGE` (via `ESP_RETURN_ON_FALSE`) em ponteiro nulo ou uso sem init.
 *
 * @par Chamada por
 * task_roda.c: `task_roda` (contexto: task). Testes: test_sensors_irq.c
 * (grupos `[irq]` e `[lab]`); test_fixture.c do tasks (`setUp`).
 */
esp_err_t sensors_hall_pulsos_coletar(uint32_t *pulsos) {
    ESP_RETURN_ON_FALSE(pulsos != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(irq_inicializado(), ESP_ERR_INVALID_STATE, TAG, "sensors_irq_init() nao foi chamado");
    /* Ler E zerar na MESMA seção crítica: se fossem dois passos, um pulso
     * chegando entre eles seria zerado sem nunca ser contado. */
    portENTER_CRITICAL(&s_mux);
    *pulsos = s_hall_pulsos;
    s_hall_pulsos = 0;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

/**
 * @brief Devolve o total acumulado de eventos descartados porque a fila de destino estava cheia.
 *
 * O total é zerado apenas em `sensors_irq_init`; o chamador calcula
 * diferenças entre leituras quando necessário.
 *
 * @param perdidos Destino do resultado (pertence ao chamador).
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `perdidos` for NULL; ESP_ERR_INVALID_STATE sem init.
 *
 * @par Contexto de execução
 * Qualquer task (`app_main`, no diagnóstico periódico). Não bloqueia. Não
 * pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): tomado em `irq_inicializado` e para ler
 *   `s_perdidos`, incrementado por `isr_entrada_digital`.
 *
 * @par Efeitos colaterais
 * `ESP_LOGE` (via `ESP_RETURN_ON_FALSE`) em ponteiro nulo ou uso sem init.
 *
 * @par Chamada por
 * main.c: `imprimir_diagnostico` (contexto: task `main`, bloco de
 * diagnóstico periódico). Testes: test_sensors_irq.c (grupo `[irq]`).
 */
esp_err_t sensors_eventos_perdidos_obter(uint32_t *perdidos) {
    ESP_RETURN_ON_FALSE(perdidos != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(irq_inicializado(), ESP_ERR_INVALID_STATE, TAG, "sensors_irq_init() nao foi chamado");
    portENTER_CRITICAL(&s_mux);
    *perdidos = s_perdidos;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}
