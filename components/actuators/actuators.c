/*
 * ============================================================================
 *  actuators.c  -  Implementação dos atuadores (relé, PWM do motor, alerta)
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Único arquivo do firmware que acessa os drivers GPIO e LEDC dos
 *    atuadores. Contém duas camadas:
 *      - lógica pura (`actuators_pct_para_duty`, `actuators_nivel_rele`,
 *        `actuators_rampa_proximo_passo`): sem hardware e sem estado,
 *        testável sem a placa;
 *      - driver fino: configuração dos pinos e do LEDC e aplicação dos
 *        comandos, sem nenhuma regra de decisão.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhuma task nem ISR própria (biblioteca passiva). Todo o código executa
 *    no contexto da task chamadora: `app_main` (`actuators_init`, e
 *    `task_assistencia_start`, que comanda motor e alerta), `task_freio`
 *    (relé) e `task_assistencia` (motor e alerta).
 *
 *  RECURSOS COMPARTILHADOS
 *  +------------------+--------------------+-----------------------------------+----------------------------------+------------------------------+
 *  | Recurso          | Tipo               | Quem escreve                      | Quem lê                          | Proteção                     |
 *  +------------------+--------------------+-----------------------------------+----------------------------------+------------------------------+
 *  | `s_inicializado` | `bool` static      | `actuators_init`,                 | `esta_inicializado` (chamada por | seção crítica `s_mux`        |
 *  |                  |                    | `actuators_deinit`                | todas as funções com hardware)   | (`portMUX`)                  |
 *  | `s_motor_pct`    | `uint8_t` static   | `actuators_init`,                 | `actuators_motor_get_duty_pct`   | seção crítica `s_mux`        |
 *  |                  |                    | `actuators_deinit`,               |                                  | (`portMUX`)                  |
 *  |                  |                    | `actuators_motor_set_duty_pct`    |                                  |                              |
 *  | `s_mux`          | `portMUX_TYPE`     | inicializado estaticamente        | todas as funções acima           | é o próprio mecanismo        |
 *  | GPIO do relé     | periférico         | `configurar_saida` (init),        | `actuators_carregador_esta_      | dono único: Task Freio       |
 *  |                  |                    | `actuators_carregador_set`        | ligado`                          |                              |
 *  | Canal LEDC motor | periférico         | `actuators_init`,                 | nenhum leitor neste arquivo      | dono único: Task Assistência |
 *  |                  |                    | `actuators_motor_set_duty_pct`,   | (os testes leem com              |                              |
 *  |                  |                    | `actuators_deinit` (`ledc_stop`)  | `ledc_get_duty`)                 |                              |
 *  | GPIO do alerta   | periférico         | `configurar_saida` (init),        | nenhum leitor neste arquivo      | dono único: Task Assistência |
 *  |                  |                    | `actuators_alerta_set`            |                                  |                              |
 *  +------------------+--------------------+-----------------------------------+----------------------------------+------------------------------+
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    API pública em include/actuators.h; constantes internas em
 *    private_include/actuators_private.h. Nenhuma fila (*queue*) nem exclusão
 *    mútua (*mutex*) é usada. Chamadores em produção (obtidos por busca):
 *      - main.c             : `actuators_init`.
 *      - task_freio.c       : `actuators_carregador_set`,
 *                             `actuators_carregador_esta_ligado`.
 *      - task_assistencia.c : `actuators_motor_set_duty_pct`,
 *                             `actuators_motor_get_duty_pct`,
 *                             `actuators_alerta_set`,
 *                             `actuators_rampa_proximo_passo`.
 *
 *  PRINCÍPIO DE SEGURANÇA
 *    Todo atuador parte desligado, e qualquer falha deve deixá-lo desligado.
 *    Um motor ligado indevidamente constitui risco ao usuário; um motor
 *    desligado indevidamente constitui apenas indisponibilidade.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    - Nenhuma função com acesso a hardware pode ser chamada de ISR (drivers
 *      GPIO/LEDC e log não são seguros nesse contexto). As funções puras
 *      podem ser chamadas de qualquer contexto.
 *    - Nenhuma função bloqueia. As seções críticas em `s_mux` contêm apenas
 *      leituras e atribuições; nenhuma chamada de driver ou de log ocorre com
 *      o `portMUX` tomado.
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_check.h"
#include "esp_log.h"

#include "actuators.h"
#include "actuators_private.h"

/* ---------------------------------------------------------------------------
 * Identificador (TAG) do módulo no sistema de log. Constante; somente
 * leitura. Usado também pelos testes em `esp_log_level_set("actuators", ...)`.
 * ------------------------------------------------------------------------- */
static const char *TAG = "actuators";

/* ---------------------------------------------------------------------------
 * Verificação de pinos repetidos entre os atuadores, em tempo de compilação.
 *
 * Justificativa de projeto: `_Static_assert` é avaliado pelo compilador, sem
 * custo em tempo de execução, e detecta um erro de menuconfig antes da
 * gravação na placa. A alternativa (verificação em `actuators_init`) só
 * revelaria o erro na partida. A colisão com pinos de outros componentes é
 * verificada em main.c (`CONFERE_ATUADOR`).
 * ------------------------------------------------------------------------- */
_Static_assert(CONFIG_BIKE_GPIO_RELE_CARREGADOR != CONFIG_BIKE_GPIO_MOTOR_PWM,
    "Rele e motor configurados no mesmo GPIO");
_Static_assert(CONFIG_BIKE_GPIO_RELE_CARREGADOR != CONFIG_BIKE_GPIO_ALERTA,
    "Rele e alerta configurados no mesmo GPIO");
_Static_assert(CONFIG_BIKE_GPIO_MOTOR_PWM != CONFIG_BIKE_GPIO_ALERTA,
    "Motor e alerta configurados no mesmo GPIO");

/* ---------------------------------------------------------------------------
 * Estado interno e seção crítica (`portMUX`).
 *
 * Justificativa de projeto:
 *   - `portMUX_TYPE` é um *spinlock*. `portENTER_CRITICAL` desabilita as
 *     interrupções no núcleo atual e, se o outro núcleo detiver o lock,
 *     aguarda em giro até sua liberação. Protege, portanto, contra acesso
 *     simultâneo dos dois núcleos do ESP32, necessário porque as tasks são
 *     criadas sem afinidade de núcleo (`xTaskCreateStatic`).
 *   - `portMUX`, e não exclusão mútua (*mutex*): o estado protegido é de
 *     poucos bytes e a seção crítica dura apenas uma leitura ou atribuição;
 *     o custo de um mutex (bloqueio, troca de contexto, herança de
 *     prioridade) seria desproporcional. A consequência de usar `portMUX`
 *     com seções longas seria aumentar a latência de interrupções; por isso
 *     nenhuma chamada de driver ou de log ocorre com o lock tomado.
 *
 *   `s_mux`          : spinlock que protege `s_inicializado` e `s_motor_pct`.
 *   `s_inicializado` : true entre `actuators_init` e `actuators_deinit`.
 *                      Escrito por `actuators_init` e `actuators_deinit`;
 *                      lido por `esta_inicializado`. Protegido por `s_mux`.
 *   `s_motor_pct`    : último duty aplicado com sucesso ao motor, em %.
 *                      Escrito por `actuators_init`, `actuators_deinit` e
 *                      `actuators_motor_set_duty_pct`; lido por
 *                      `actuators_motor_get_duty_pct`. Protegido por `s_mux`.
 * ------------------------------------------------------------------------- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool    s_inicializado = false;
static uint8_t s_motor_pct    = 0;

/**
 * @brief Informa se `actuators_init` já foi executada com sucesso.
 *
 * @return true se o módulo está inicializado; false caso contrário.
 *
 * @par Contexto de execução
 * Task chamadora das funções da API. Não bloqueia (seção crítica de uma
 * leitura). Não deve ser chamada de ISR (usa `portENTER_CRITICAL`, e não a
 * variante `_ISR`).
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a leitura de `s_inicializado`, escrito por
 *   `actuators_init` e `actuators_deinit`.
 *
 * @par Chamada por
 * actuators.c: `actuators_init`, `actuators_deinit`, `actuators_carregador_set`,
 * `actuators_carregador_esta_ligado`, `actuators_motor_set_duty_pct`,
 * `actuators_motor_get_duty_pct`, `actuators_alerta_set`.
 */
static bool esta_inicializado(void) {
    portENTER_CRITICAL(&s_mux);
    bool v = s_inicializado;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

/* ============================================================================
 *  Lógica pura
 * ========================================================================== */

/**
 * @brief Converte percentual em contagem de duty do LEDC, com arredondamento ao inteiro mais próximo.
 *
 * Fórmula: (pct x `ACTUATORS_MOTOR_DUTY_MAX` + 50) / 100. A parcela "+ 50"
 * realiza o arredondamento (por exemplo, 50 % resulta em 511,5, arredondado
 * para 512). O maior produto intermediário, 100 x 1023 + 50 = 102350, cabe
 * em `uint32_t`.
 *
 * @param pct Duty em %; valores acima de `ACTUATORS_PCT_MAX` (100) são saturados em 100.
 * @return Contagem de duty na faixa 0..`ACTUATORS_MOTOR_DUTY_MAX` (1023).
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 *
 * @par Chamada por
 * actuators.c: `actuators_motor_set_duty_pct`. Testes: test_actuators.c
 * (grupo `[logica]` e verificações do duty no grupo `[hw]`).
 */
uint32_t actuators_pct_para_duty(uint8_t pct) {
    if (pct > ACTUATORS_PCT_MAX) {
        pct = (uint8_t)ACTUATORS_PCT_MAX;
    }
    return ((uint32_t)pct * ACTUATORS_MOTOR_DUTY_MAX + 50U) / 100U;
}

/**
 * @brief Devolve o nível lógico do pino do relé para o estado desejado, dada a polaridade.
 *
 * O pino fica em nível alto quando o estado desejado coincide com a
 * polaridade ativa: ligado com ativo-alto, ou desligado com ativo-baixo.
 *
 * @param ligado Estado desejado do relé (true = fechado).
 * @param ativo_alto true se o relé fecha com nível alto.
 * @return 1 (nível alto) ou 0 (nível baixo).
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 *
 * @par Chamada por
 * actuators.c: `actuators_init`, `actuators_carregador_set`,
 * `actuators_carregador_esta_ligado`. Testes: test_actuators.c (grupo
 * `[logica]` e macros `NIVEL_RELE_LIGADO`/`NIVEL_RELE_DESLIGADO`).
 */
uint32_t actuators_nivel_rele(bool ligado, bool ativo_alto) {
    return (ligado == ativo_alto) ? 1U : 0U;
}

/**
 * @brief Calcula o próximo duty (em %) de uma rampa por software, limitado a `passo_pct` por chamada.
 *
 * Algoritmo: (1) satura `alvo_pct` e `atual_pct` em 100; (2) se o passo for 0
 * ou o valor atual já for o alvo, devolve o alvo; (3) subindo, soma o passo em
 * `uint16_t` e limita ao alvo; (4) descendo, compara primeiro a distância ao
 * alvo com o passo, para que a subtração em aritmética sem sinal nunca fique
 * negativa. Invariante: o resultado nunca ultrapassa o alvo, em nenhum dos
 * sentidos.
 *
 * Justificativa de projeto: a rampa é feita por software, e não pelo *fade*
 * do LEDC, porque o *fade* em hardware não pode ser interrompido; um corte
 * do motor (por exemplo, ao acionar o freio) precisa ter efeito imediato.
 *
 * @param atual_pct Duty atual, em %.
 * @param alvo_pct Duty de destino, em %.
 * @param passo_pct Variação máxima por chamada, em %; 0 desativa a rampa.
 * @return Próximo duty, em %, na faixa 0..100.
 *
 * @par Contexto de execução
 * Qualquer contexto, inclusive ISR. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nenhum (função pura).
 *
 * @par Chamada por
 * task_assistencia.c: `avaliar` (contexto: task `task_assistencia`, a cada
 * passo de rampa). Testes: test_actuators.c (grupo `[logica]`).
 */
uint8_t actuators_rampa_proximo_passo(uint8_t atual_pct, uint8_t alvo_pct, uint8_t passo_pct) {
    if (alvo_pct  > ACTUATORS_PCT_MAX) { alvo_pct  = (uint8_t)ACTUATORS_PCT_MAX; }
    if (atual_pct > ACTUATORS_PCT_MAX) { atual_pct = (uint8_t)ACTUATORS_PCT_MAX; }

    if (passo_pct == 0U || atual_pct == alvo_pct) {
        return alvo_pct;
    }
    if (atual_pct < alvo_pct) {
        /* `uint16_t` evita estouro de `uint8_t` na soma: após a saturação,
         * `atual_pct` <= 100 e `passo_pct` <= 255, logo a soma chega a 355. */
        uint16_t proximo = (uint16_t)atual_pct + passo_pct;
        return (proximo >= alvo_pct) ? alvo_pct : (uint8_t)proximo;
    }
    /* Descendo: compara a distância antes de subtrair, para que
     * `atual_pct - passo_pct` nunca resulte em valor negativo (que, convertido
     * para `uint8_t`, daria a volta para perto de 255). */
    return ((atual_pct - alvo_pct) <= passo_pct) ? alvo_pct : (uint8_t)(atual_pct - passo_pct);
}

/* ============================================================================
 *  Driver fino
 * ========================================================================== */

/**
 * @brief Configura um GPIO como saída já no nível inicial indicado.
 *
 * Ordem de operações: (1) pré-carrega o nível no registrador de saída, antes
 * de habilitar o driver do pino, para que o pino não passe por um nível
 * indesejado (por exemplo, um relé ativo-baixo fechando por instantes);
 * (2) configura o pino; (3) reaplica o nível, garantindo o estado final.
 *
 * Justificativa de projeto: usa-se `GPIO_MODE_INPUT_OUTPUT`, e não apenas
 * `GPIO_MODE_OUTPUT`, para manter o *buffer* de entrada habilitado; assim
 * `gpio_get_level` lê o nível elétrico real do pino. Com `GPIO_MODE_OUTPUT`
 * a leitura devolveria sempre 0, e `actuators_carregador_esta_ligado` e os
 * testes `[hw]` não poderiam confirmar o efeito físico.
 *
 * @param pino GPIO a configurar (deve aceitar saída: 0 a 33 no ESP32).
 * @param nivel_inicial Nível lógico inicial (0 ou 1).
 * @return ESP_OK; ou o erro de `gpio_config` (por exemplo, ESP_ERR_INVALID_ARG
 *         para pino inválido) ou de `gpio_set_level`.
 *
 * @par Contexto de execução
 * Task chamadora de `actuators_init` (`app_main` ou teste). Não bloqueia.
 * Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Nenhuma variável `static`. Escreve a configuração do GPIO indicado.
 *
 * @par Efeitos colaterais
 * Configuração de GPIO; log `ESP_LOGE` (via `ESP_RETURN_ON_ERROR`) se
 * `gpio_config` falhar. O retorno do primeiro `gpio_set_level` é ignorado
 * deliberadamente: um erro nele reaparece em `gpio_config`.
 *
 * @par Chamada por
 * actuators.c: `actuators_init` (relé e alerta).
 */
static esp_err_t configurar_saida(gpio_num_t pino, uint32_t nivel_inicial) {
    /* Pré-carrega o nível antes de habilitar o driver de saída. */
    (void)gpio_set_level(pino, nivel_inicial);

    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pino,
        .mode         = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&cfg), TAG, "gpio_config falhou no GPIO %d", (int)pino);
    return gpio_set_level(pino, nivel_inicial);
}

/**
 * @brief Configura os GPIO do relé e do alerta e o PWM do motor, e coloca todos os atuadores no estado seguro.
 *
 * Ordem de operações: (1) relé e alerta como saídas, já desligados;
 * (2) timer do LEDC; (3) canal do LEDC com duty 0; (4) marca o módulo como
 * inicializado e zera `s_motor_pct`. A marcação ocorre por último para que
 * nenhuma outra função aceite comandos antes de o hardware estar pronto.
 *
 * Se uma etapa falhar, as anteriores permanecem configuradas, porém em estado
 * seguro, e o módulo continua não inicializado. Um driver de produção
 * desfaria as etapas anteriores.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se já inicializado; ou o
 *         erro de `configurar_saida`, `ledc_timer_config` (ESP_FAIL se a
 *         combinação frequência x resolução for inviável) ou `ledc_channel_config`.
 *
 * @par Contexto de execução
 * `app_main`, antes da criação das tasks (etapa 3 da inicialização em main.c,
 * após `bike_state_init`). Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a escrita de `s_inicializado` (true) e de
 *   `s_motor_pct` (0); as mesmas variáveis são acessadas por
 *   `esta_inicializado`, `actuators_deinit`, `actuators_motor_set_duty_pct` e
 *   `actuators_motor_get_duty_pct`.
 * - GPIO do relé, GPIO do alerta, timer 0 e canal 0 do LEDC.
 *
 * @par Efeitos colaterais
 * Configura GPIO e LEDC. Log `ESP_LOGI` com a pinagem e a frequência
 * efetivas (registro único da partida, útil para conferir o menuconfig);
 * `ESP_LOGW` em chamada repetida (uso indevido, porém sem efeito sobre o
 * hardware); `ESP_LOGE` (via `ESP_RETURN_ON_ERROR`) em erro de driver.
 *
 * @par Chamada por
 * main.c: `app_main` (com `ESP_ERROR_CHECK`). Testes: test_actuators.c:
 * `setUp` e casos de ciclo de vida; tasks/test_apps/main/test_fixture.c: `setUp`.
 */
esp_err_t actuators_init(void) {
    if (esta_inicializado()) {
        ESP_LOGW(TAG, "init chamado mais de uma vez");
        return ESP_ERR_INVALID_STATE;
    }

    /* 1) Saídas digitais, já no estado seguro. */
    ESP_RETURN_ON_ERROR(
        configurar_saida(ACT_PIN_RELE, actuators_nivel_rele(false, ACTUATORS_RELE_ATIVO_ALTO)),
        TAG, "falha ao configurar rele");
    ESP_RETURN_ON_ERROR(
        configurar_saida(ACT_PIN_ALERTA, ACT_ALERTA_NIVEL_DESLIGADO),
        TAG, "falha ao configurar alerta");

    /* 2) PWM do motor com o LEDC: timer (frequência e resolução). */
    const ledc_timer_config_t timer = {
        .speed_mode      = ACT_MOTOR_LEDC_MODE,
        .duty_resolution = (ledc_timer_bit_t)ACTUATORS_MOTOR_PWM_BITS,
        .timer_num       = ACT_MOTOR_LEDC_TIMER,
        .freq_hz         = CONFIG_BIKE_MOTOR_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    /* Pode falhar com ESP_FAIL se a combinação frequência x resolução não
     * couber no divisor do relógio (por exemplo, 40 kHz com 14 bits). Com os
     * 10 bits fixados em `ACTUATORS_MOTOR_PWM_BITS`, toda a faixa do Kconfig
     * (100 Hz a 40 kHz) é atendida. */
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), TAG, "ledc_timer_config falhou");

    /* 3) Canal do LEDC ligado ao pino do motor. O campo `intr_type` está
     * marcado como obsoleto (*deprecated*) no ESP-IDF v6.1.1 (a interrupção é
     * gerida pelo driver); a linha permanece comentada para evitar o aviso de
     * compilação. */
    const ledc_channel_config_t canal = {
        .gpio_num   = ACT_PIN_MOTOR,
        .speed_mode = ACT_MOTOR_LEDC_MODE,
        .channel    = ACT_MOTOR_LEDC_CANAL,
        // .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = ACT_MOTOR_LEDC_TIMER,
        .duty       = 0,     /* o canal parte com o motor parado */
        .flags.output_invert = ACT_MOTOR_INVERTIDO,
        .hpoint     = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&canal), TAG, "ledc_channel_config falhou");

    /* Observação: se uma etapa acima falhar, as anteriores permanecem
     * configuradas, porém em estado seguro. A simplificação é aceitável nesta
     * versão; um driver de produção desfaria as etapas anteriores. */

    /* 4) Marca o módulo como inicializado (último passo). */
    portENTER_CRITICAL(&s_mux);
    s_inicializado = true;
    s_motor_pct    = 0;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "inicializado: rele=GPIO%d (ativo %s), motor=GPIO%d @ %d Hz, alerta=GPIO%d",
        (int)ACT_PIN_RELE, ACTUATORS_RELE_ATIVO_ALTO ? "alto" : "baixo",
        (int)ACT_PIN_MOTOR, CONFIG_BIKE_MOTOR_PWM_FREQ_HZ, (int)ACT_PIN_ALERTA);
    return ESP_OK;
}

/**
 * @brief Leva todos os atuadores ao estado seguro, para o canal LEDC e marca o módulo como não inicializado.
 *
 * Ordem de operações: (1) `actuators_desligar_tudo`, executada ainda com o
 * módulo marcado como inicializado (do contrário as funções de comando
 * recusariam a chamada); (2) `ledc_stop` com nível ocioso 0, cujo retorno é
 * ignorado deliberadamente, pois o duty já foi zerado na etapa 1; (3) marca
 * o módulo como não inicializado e zera `s_motor_pct`.
 *
 * @return ESP_OK em sucesso; ESP_ERR_INVALID_STATE se o módulo não estava
 *         inicializado; ou o primeiro erro de `actuators_desligar_tudo` (o
 *         módulo é marcado como não inicializado mesmo nesse caso).
 *
 * @par Contexto de execução
 * Task de teste (Unity). O firmware não a chama. Não bloqueia. Não pode ser
 * chamada de ISR. Exige que nenhuma task esteja comandando os atuadores: a
 * verificação de `s_inicializado` e o uso do hardware não são atômicos.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): protege a escrita de `s_inicializado` (false) e de
 *   `s_motor_pct` (0); as mesmas variáveis são acessadas por
 *   `esta_inicializado`, `actuators_init`, `actuators_motor_set_duty_pct` e
 *   `actuators_motor_get_duty_pct`.
 * - GPIO do relé, GPIO do alerta e canal 0 do LEDC (via `actuators_desligar_tudo` e `ledc_stop`).
 *
 * @par Efeitos colaterais
 * Desliga os três atuadores e para o canal LEDC. Log `ESP_LOGW` se chamada
 * sem inicialização (uso indevido, sem efeito sobre o hardware).
 *
 * @par Chamada por
 * Testes: test_actuators.c: `setUp`, `tearDown` e casos de ciclo de vida;
 * tasks/test_apps/main/test_fixture.c: `fixture_desmontar_tudo`;
 * tasks/test_apps/main/test_task_assistencia.c: caso "start sem o actuators
 * inicializado falha e nao cria a task".
 */
esp_err_t actuators_deinit(void) {
    if (!esta_inicializado()) {
        ESP_LOGW(TAG, "deinit chamado sem init");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = actuators_desligar_tudo();

    (void)ledc_stop(ACT_MOTOR_LEDC_MODE, ACT_MOTOR_LEDC_CANAL, 0);

    portENTER_CRITICAL(&s_mux);
    s_inicializado = false;
    s_motor_pct    = 0;
    portEXIT_CRITICAL(&s_mux);
    return err;
}

/**
 * @brief Liga ou desliga o relé do carregador, respeitando a polaridade configurada.
 *
 * @param ligado true para fechar o relé (carregador ligado); false para abri-lo.
 * @return ESP_OK; ESP_ERR_INVALID_STATE se o módulo não estiver inicializado;
 *         ou o erro de `gpio_set_level`.
 *
 * @par Contexto de execução
 * Task `task_freio` (dono único do relé) ou task chamadora de
 * `actuators_desligar_tudo`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): via `esta_inicializado`, leitura de `s_inicializado`.
 * - GPIO do relé: escrito aqui e por `configurar_saida`; lido por
 *   `actuators_carregador_esta_ligado`. Sem proteção adicional: o único
 *   escritor em produção é a Task Freio.
 *
 * @par Efeitos colaterais
 * GPIO do relé. Log `ESP_LOGI` a cada comando: a Task Freio só o chama quando
 * a ação muda (evento pouco frequente e relevante para a bancada);
 * `ESP_LOGE` (via `ESP_RETURN_ON_*`) em erro.
 *
 * @par Chamada por
 * task_freio.c: `avaliar` (contexto: task `task_freio`); actuators.c:
 * `actuators_desligar_tudo`. Testes: test_actuators.c.
 */
esp_err_t actuators_carregador_set(bool ligado) {
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
        "actuators_init() nao foi chamado");

    ESP_RETURN_ON_ERROR(
        gpio_set_level(ACT_PIN_RELE, actuators_nivel_rele(ligado, ACTUATORS_RELE_ATIVO_ALTO)),
        TAG, "gpio_set_level do rele falhou");

    ESP_LOGI(TAG, "carregador %s", ligado ? "LIGADO" : "desligado");
    return ESP_OK;
}

/**
 * @brief Lê o estado real do relé a partir do nível elétrico do pino.
 *
 * O pino é lido com `gpio_get_level` (possível porque `configurar_saida` usa
 * `GPIO_MODE_INPUT_OUTPUT`) e comparado com o nível de "ligado" da
 * polaridade configurada. Não há cópia armazenada do estado do relé: o
 * hardware é a fonte da verdade.
 *
 * @param ligado Destino do resultado, alocado pelo chamador; não pode ser NULL.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `ligado` for NULL; ESP_ERR_INVALID_STATE
 *         se o módulo não estiver inicializado.
 *
 * @par Contexto de execução
 * Task `task_freio`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): via `esta_inicializado`, leitura de `s_inicializado`.
 * - GPIO do relé: lido aqui; escrito por `actuators_carregador_set`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGE` (via `ESP_RETURN_ON_FALSE`) em erro.
 *
 * @par Chamada por
 * task_freio.c: `avaliar` (contexto: task `task_freio`, antes e depois de
 * comandar o relé). Testes: test_actuators.c;
 * tasks/test_apps/main/test_task_freio.c: `carregador_ligado`.
 */
esp_err_t actuators_carregador_esta_ligado(bool *ligado) {
    ESP_RETURN_ON_FALSE(ligado != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
        "actuators_init() nao foi chamado");

    int nivel = gpio_get_level(ACT_PIN_RELE);
    *ligado = ((uint32_t)nivel == actuators_nivel_rele(true, ACTUATORS_RELE_ATIVO_ALTO));
    return ESP_OK;
}

/**
 * @brief Aplica ao motor o duty indicado, em percentual (0 a 100 %).
 *
 * Ordem de operações: (1) valida inicialização e faixa; (2) grava o duty no
 * LEDC (`ledc_set_duty`) e o efetiva (`ledc_update_duty`); (3) somente após
 * sucesso no hardware, registra `pct` em `s_motor_pct`. Valor fora da faixa
 * é rejeitado sem alterar o hardware nem `s_motor_pct`.
 *
 * @param pct Duty desejado, em %, na faixa 0..`ACTUATORS_PCT_MAX` (100).
 * @return ESP_OK; ESP_ERR_INVALID_STATE se o módulo não estiver inicializado;
 *         ESP_ERR_INVALID_ARG se `pct` > 100; ou o erro do driver LEDC.
 *
 * @par Contexto de execução
 * Task `task_assistencia` (dono único do motor); `app_main`, via
 * `task_assistencia_start`, antes da criação da task; ou task chamadora de
 * `actuators_desligar_tudo`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): via `esta_inicializado`, leitura de `s_inicializado`;
 *   diretamente, escrita de `s_motor_pct`, lida por `actuators_motor_get_duty_pct`.
 * - Canal 0 do LEDC: escrito aqui, por `actuators_init` e por `actuators_deinit`.
 *
 * @par Efeitos colaterais
 * PWM do motor. Log `ESP_LOGD` a cada comando: nível de depuração porque a
 * função é chamada a cada passo de rampa (ciclo de 50 ms da Task
 * Assistência) e inundaria o console; com o nível padrão INFO
 * (`CONFIG_LOG_DEFAULT_LEVEL=3`) a mensagem não é emitida. `ESP_LOGE` (via
 * `ESP_RETURN_ON_*`) em erro.
 *
 * @par Chamada por
 * task_assistencia.c: `avaliar`, `task_assistencia` (estado seguro ao sair) e
 * `task_assistencia_start` (estado seguro antes de criar a task); actuators.c:
 * `actuators_desligar_tudo`. Testes: test_actuators.c;
 * tasks/test_apps/main/test_task_assistencia.c.
 */
esp_err_t actuators_motor_set_duty_pct(uint8_t pct) {
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
        "actuators_init() nao foi chamado");
    ESP_RETURN_ON_FALSE(pct <= ACTUATORS_PCT_MAX, ESP_ERR_INVALID_ARG, TAG,
        "duty %u%% invalido (max %u%%)", (unsigned)pct, (unsigned)ACTUATORS_PCT_MAX);
    ESP_RETURN_ON_ERROR(
        ledc_set_duty(ACT_MOTOR_LEDC_MODE, ACT_MOTOR_LEDC_CANAL, actuators_pct_para_duty(pct)),
        TAG, "ledc_set_duty falhou");
    ESP_RETURN_ON_ERROR(
        ledc_update_duty(ACT_MOTOR_LEDC_MODE, ACT_MOTOR_LEDC_CANAL),
        TAG, "ledc_update_duty falhou");

    portENTER_CRITICAL(&s_mux);
    s_motor_pct = pct;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGD(TAG, "motor duty = %u%%", (unsigned)pct);
    return ESP_OK;
}

/**
 * @brief Devolve o último duty aplicado com sucesso ao motor, em %.
 *
 * O valor provém de `s_motor_pct`, e não do registrador do LEDC, pois a
 * conversão percentual -> contagem não é inversível sem ambiguidade.
 *
 * @param pct Destino do resultado, alocado pelo chamador; não pode ser NULL.
 * @return ESP_OK; ESP_ERR_INVALID_ARG se `pct` for NULL; ESP_ERR_INVALID_STATE
 *         se o módulo não estiver inicializado.
 *
 * @par Contexto de execução
 * Task `task_assistencia`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): via `esta_inicializado`, leitura de `s_inicializado`;
 *   diretamente, leitura de `s_motor_pct`, escrito por
 *   `actuators_motor_set_duty_pct`, `actuators_init` e `actuators_deinit`.
 *
 * @par Efeitos colaterais
 * Log `ESP_LOGE` (via `ESP_RETURN_ON_FALSE`) em erro.
 *
 * @par Chamada por
 * task_assistencia.c: `avaliar` (contexto: task `task_assistencia`; o duty
 * real é a referência da rampa). Testes: test_actuators.c;
 * tasks/test_apps/main/test_task_assistencia.c: `motor`.
 */
esp_err_t actuators_motor_get_duty_pct(uint8_t *pct) {
    ESP_RETURN_ON_FALSE(pct != NULL, ESP_ERR_INVALID_ARG, TAG, "ponteiro nulo");
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
        "actuators_init() nao foi chamado");
    portENTER_CRITICAL(&s_mux);
    *pct = s_motor_pct;
    portEXIT_CRITICAL(&s_mux);
    return ESP_OK;
}

/**
 * @brief Liga ou desliga o alerta local (buzzer).
 *
 * @param ligado true para acionar o buzzer; false para silenciá-lo.
 * @return ESP_OK; ESP_ERR_INVALID_STATE se o módulo não estiver inicializado;
 *         ou o erro de `gpio_set_level`.
 *
 * @par Contexto de execução
 * Task `task_assistencia`; `app_main`, via `task_assistencia_start`; ou task
 * chamadora de `actuators_desligar_tudo`. Não bloqueia. Não pode ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * - `s_mux` (`portMUX`): via `esta_inicializado`, leitura de `s_inicializado`.
 * - GPIO do alerta: escrito aqui e por `configurar_saida`. Sem proteção
 *   adicional: o único escritor em produção é a Task Assistência.
 *
 * @par Efeitos colaterais
 * GPIO do alerta. Log `ESP_LOGD` (diagnóstico; não emitido com o nível
 * padrão INFO); `ESP_LOGE` (via `ESP_RETURN_ON_*`) em erro.
 *
 * @par Chamada por
 * task_assistencia.c: `avaliar` (somente quando o alerta muda),
 * `task_assistencia` (estado seguro ao sair) e `task_assistencia_start`;
 * actuators.c: `actuators_desligar_tudo`. Testes: test_actuators.c.
 */
esp_err_t actuators_alerta_set(bool ligado) {
    ESP_RETURN_ON_FALSE(esta_inicializado(), ESP_ERR_INVALID_STATE, TAG,
        "actuators_init() nao foi chamado");
    ESP_RETURN_ON_ERROR(
        gpio_set_level(ACT_PIN_ALERTA, ligado ? ACT_ALERTA_NIVEL_LIGADO : ACT_ALERTA_NIVEL_DESLIGADO),
        TAG, "gpio_set_level do alerta falhou");
    ESP_LOGD(TAG, "alerta %s", ligado ? "ligado" : "desligado");
    return ESP_OK;
}

/**
 * @brief Leva todos os atuadores ao estado seguro, na ordem motor, carregador, alerta.
 *
 * Ordem de segurança: primeiro a fonte de movimento (motor), depois a carga
 * elétrica (carregador) e por último o aviso (alerta). Os três comandos são
 * sempre executados, mesmo que um falhe: a impossibilidade de parar o motor
 * não pode impedir o desligamento do relé.
 *
 * @return ESP_OK se os três comandos tiveram sucesso; caso contrário, o
 *         primeiro erro encontrado, na ordem motor, carregador, alerta
 *         (ESP_ERR_INVALID_STATE se o módulo não estiver inicializado).
 *
 * @par Contexto de execução
 * Task chamadora de `actuators_deinit` ou de teste. Não bloqueia. Não pode
 * ser chamada de ISR.
 *
 * @par Recursos compartilhados
 * Os de `actuators_motor_set_duty_pct`, `actuators_carregador_set` e
 * `actuators_alerta_set` (`s_mux`, `s_motor_pct`, canal LEDC, GPIO do relé e
 * do alerta). Nenhum lock é mantido entre as três chamadas.
 *
 * @par Efeitos colaterais
 * Os das três funções chamadas, inclusive o log `ESP_LOGI` "carregador desligado".
 *
 * @par Chamada por
 * actuators.c: `actuators_deinit`. Testes: test_actuators.c.
 */
esp_err_t actuators_desligar_tudo(void) {
    esp_err_t r_motor = actuators_motor_set_duty_pct(0);
    esp_err_t r_carr  = actuators_carregador_set(false);
    esp_err_t r_alert = actuators_alerta_set(false);

    if (r_motor != ESP_OK) { return r_motor; }
    if (r_carr  != ESP_OK) { return r_carr;  }
    return r_alert;
}
