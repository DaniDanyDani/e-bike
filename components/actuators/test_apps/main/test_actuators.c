/*
 * ============================================================================
 *  test_actuators.c  -  Testes unitários do componente actuators
 * ============================================================================
 *
 *  OBJETIVO DO GRUPO
 *    Verificar, de forma isolada, cada funcionalidade pública do componente
 *    actuators: funções puras (conversão de duty, polaridade do relé, rampa),
 *    ciclo de vida (init/deinit e uso antes do init), estado seguro na
 *    partida e no desligamento, comando de cada atuador e independência
 *    entre eles. Os testes de hardware leem de volta o pino (`gpio_get_level`)
 *    e o registrador do LEDC (`ledc_get_duty`), e não valores armazenados.
 *
 *  TAGS
 *    `[actuators][logica]` (macro `TAG_LOGICA`): funções puras; não acessam
 *        hardware.
 *    `[actuators][hw]` (macro `TAG_HW`): comandam e leem de volta os GPIO do
 *        relé, do motor e do alerta e o canal 0 do LEDC.
 *
 *  PRECONDIÇÕES DE HARDWARE
 *    - `[logica]`: apenas a placa ESP32 conectada pela USB.
 *    - `[hw]`: apenas a placa; não há laço de retorno entre pinos. Os
 *      módulos do relé (GPIO 23), do motor (GPIO 22) e do alerta (GPIO 21),
 *      valores padrão do menuconfig, podem permanecer conectados (o relé
 *      comuta, o buzzer soa e o LED acende durante os testes), mas o relé
 *      não deve estar ligado a uma carga real.
 *    - A polaridade do relé configurada (`CONFIG_BIKE_RELE_ATIVO_ALTO`) é
 *      respeitada pelos testes, que calculam o nível esperado com
 *      `actuators_nivel_rele`.
 *
 *  PADRÃO
 *    Arrange -> Act -> Assert. A fixture (`setUp`/`tearDown`) garante
 *    isolamento entre os casos.
 *
 *  O QUE CADA TEST_CASE VERIFICA (35 casos: 16 `[logica]`, 19 `[hw]`)
 *    [logica] pct_para_duty
 *      "pct_para_duty: 0% vira duty 0"                 limite inferior.
 *      "pct_para_duty: 100% vira duty maximo"          limite superior (1023).
 *      "pct_para_duty: 50% arredonda para o mais proximo (512)"
 *                                                      arredondamento, e não truncamento.
 *      "pct_para_duty: 1% nao some (vira duty 10)"     o menor degrau não se anula.
 *      "pct_para_duty: acima de 100 satura no maximo"  saturação em 101 e 255.
 *      "pct_para_duty: e monotonica de 0 a 100"        propriedade: duty nunca diminui.
 *    [logica] nivel_rele
 *      "nivel_rele: ativo-alto liga com 1 e desliga com 0"
 *      "nivel_rele: ativo-baixo liga com 0 e desliga com 1"
 *    [hw] ciclo de vida
 *      "init duplo retorna INVALID_STATE"              segunda inicialização recusada.
 *      "deinit seguido de init permite reinicializar"  reinicialização possível.
 *      "deinit sem init retorna INVALID_STATE"         deinit repetido recusado.
 *      "operacoes antes do init retornam INVALID_STATE"
 *                                                      todos os comandos recusados sem init.
 *    [hw] estado seguro na partida
 *      "apos o init tudo esta desligado (estado seguro)"
 *                                                      relé, duty e alerta desligados no hardware.
 *    [hw] carregador
 *      "carregador_set(true) leva o pino ao nivel de ligado"
 *      "carregador_set(false) leva o pino ao nivel de desligado"
 *      "carregador_esta_ligado reflete o pino real"
 *      "carregador_esta_ligado com ponteiro NULL retorna INVALID_ARG"
 *    [hw] motor
 *      "motor_set_duty_pct aplica o duty no hardware"  60 % chega ao registrador.
 *      "motor_get_duty_pct devolve o ultimo valor aplicado"
 *      "motor aceita o limite exato de 100%"           limite superior válido.
 *      "motor volta a zero depois de subir"            descida a 0 %.
 *      "motor rejeita 101% e mantem o duty anterior"   primeiro valor inválido.
 *      "motor_get_duty_pct com ponteiro NULL retorna INVALID_ARG"
 *    [hw] alerta
 *      "alerta_set liga e desliga o pino"
 *    [hw] independência e estado seguro
 *      "atuadores sao independentes entre si"          comandar o relé não altera motor nem alerta.
 *      "desligar_tudo leva os tres atuadores ao estado seguro"
 *      "deinit deixa o rele e o motor desligados"
 *    [logica] rampa_passo
 *      "rampa_passo: sobe no maximo passo_pct por chamada"
 *      "rampa_passo: desce no maximo passo_pct por chamada"
 *      "rampa_passo: nao ultrapassa o alvo subindo"
 *      "rampa_passo: nao ultrapassa o alvo descendo (sem underflow)"
 *      "rampa_passo: atual igual ao alvo devolve o alvo"
 *      "rampa_passo: passo 0 vai direto ao alvo"
 *      "rampa_passo: valores acima de 100 sao saturados"
 *      "rampa_passo: converge ao alvo em passos finitos"
 *                                                      propriedade: 0 -> 100 com passo 7 em 15 passos.
 *
 *  Comportamento esperado em execução e restrições de uso: final do arquivo.
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "unity.h"

#include "actuators.h"
#include "actuators_private.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Tags do menu do Unity: permitem executar cada grupo separadamente. */
#define TAG_LOGICA  "[actuators][logica]"
#define TAG_HW      "[actuators][hw]"

/* ---------------------------------------------------------------------------
 * Espera, em *ticks*, antes de ler o duty do LEDC, para que o PWM complete ao
 * menos um ciclo. Origem: com o FreeRTOS a 100 Hz (`CONFIG_FREERTOS_HZ=100`,
 * 1 tick = 10 ms), `vTaskDelay(2)` espera entre 10 ms e 20 ms, o que cobre
 * com folga um ciclo a 5 kHz (200 us) e um ciclo na frequência mínima do
 * Kconfig, 100 Hz (10 ms).
 * ------------------------------------------------------------------------- */
#define PWM_PROPAGACAO_TICKS  2

/**
 * @brief Lê o duty efetivo do canal do motor no LEDC, após aguardar a propagação do PWM.
 *
 * @return Duty em contagens do LEDC (0..`ACTUATORS_MOTOR_DUTY_MAX`).
 *
 * @par Contexto de execução
 * Task do Unity. Bloqueante por `PWM_PROPAGACAO_TICKS` (10 ms a 20 ms).
 *
 * @par Recursos compartilhados
 * Canal 0 do LEDC (somente leitura); escrito por actuators.c.
 *
 * @par Chamada por
 * test_actuators.c: TEST_CASE do grupo `[hw]` que verificam o motor.
 */
static uint32_t duty_hw(void) {
    vTaskDelay(PWM_PROPAGACAO_TICKS);
    return ledc_get_duty(ACT_MOTOR_LEDC_MODE, ACT_MOTOR_LEDC_CANAL);
}

/* ---------------------------------------------------------------------------
 * Asserções auxiliares para `esp_err_t`.
 * Justificativa: a mensagem de falha exibe o nome do erro
 * (`esp_err_to_name`), e não apenas o número. A expressão é avaliada uma
 * única vez e guardada em variável local: uma macro que usasse o parâmetro
 * duas vezes executaria duas vezes uma chamada com efeito colateral (por
 * exemplo, dois `actuators_init`).
 * ------------------------------------------------------------------------- */
#define ASSERT_ESP(esperado, expressao)                                        \
    do {                                                                       \
        esp_err_t err_assert_ = (expressao);                                   \
        TEST_ASSERT_EQUAL_MESSAGE((esperado), err_assert_,                     \
            esp_err_to_name(err_assert_));                                     \
    } while (0)
#define ASSERT_ESP_OK(expressao)  ASSERT_ESP(ESP_OK, (expressao))

/* ---------------------------------------------------------------------------
 * Nível esperado do pino do relé para ligado e desligado, com a polaridade
 * efetivamente configurada. Usa a função pura verificada no grupo `[logica]`.
 * ------------------------------------------------------------------------- */
#define NIVEL_RELE_LIGADO     actuators_nivel_rele(true,  ACTUATORS_RELE_ATIVO_ALTO)
#define NIVEL_RELE_DESLIGADO  actuators_nivel_rele(false, ACTUATORS_RELE_ATIVO_ALTO)

/* ============================ FIXTURE =====================================
 * O Unity chama `setUp` antes e `tearDown` depois de cada TEST_CASE.
 * Ordem de montagem (`setUp`): (1) deinit defensivo; (2) init.
 * Ordem de desmontagem (`tearDown`): (1) deinit (atuadores em estado
 * seguro); (2) restauração do nível de log da TAG "actuators" para INFO.
 * Consequência: todo teste começa com os atuadores recém-inicializados e
 * desligados, mesmo que o teste anterior tenha falhado no meio.
 * ========================================================================== */

/**
 * @brief Prepara cada teste: desfaz qualquer inicialização residual e inicializa os atuadores.
 *
 * @par Contexto de execução
 * Task do Unity, antes de cada TEST_CASE. Não bloqueia.
 *
 * @par Recursos compartilhados
 * `s_inicializado`, `s_motor_pct` (actuators.c, sob `portMUX`), GPIO do relé e
 * do alerta e canal 0 do LEDC, via `actuators_deinit` e `actuators_init`.
 *
 * @par Efeitos colaterais
 * Aborta (`ESP_ERROR_CHECK`) se a inicialização falhar. O retorno de
 * `actuators_deinit` é ignorado deliberadamente: ESP_ERR_INVALID_STATE
 * significa apenas que o módulo já estava desmontado.
 *
 * @par Chamada por
 * Unity, antes de cada TEST_CASE deste arquivo.
 */
void setUp(void) {
    (void)actuators_deinit();            /* partida limpa; erro ignorado deliberadamente */
    ESP_ERROR_CHECK(actuators_init());
}

/**
 * @brief Encerra cada teste: leva os atuadores ao estado seguro e restaura o nível de log.
 *
 * @par Contexto de execução
 * Task do Unity, após cada TEST_CASE (inclusive em falha). Não bloqueia.
 *
 * @par Recursos compartilhados
 * Os mesmos de `setUp`, via `actuators_deinit`; nível de log da TAG "actuators".
 *
 * @par Chamada por
 * Unity, após cada TEST_CASE deste arquivo.
 */
void tearDown(void) {
    (void)actuators_deinit();            /* atuadores em estado seguro */
    esp_log_level_set("actuators", ESP_LOG_INFO);
}

/**
 * @brief Suprime o log da TAG "actuators" durante o teste corrente.
 *
 * Os testes que provocam erros deliberadamente geram `ESP_LOGE`/`ESP_LOGW`;
 * a supressão evita que o relatório sugira falha real. O nível é restaurado
 * em `tearDown`.
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nível de log da TAG "actuators" (configuração global do `esp_log`).
 *
 * @par Chamada por
 * test_actuators.c: TEST_CASE que provocam erros de ciclo de vida ou de argumento.
 */
static void silenciar_log(void) {
    esp_log_level_set("actuators", ESP_LOG_NONE);
}

/* ============================================================================
 *  GRUPO [logica]: funções puras
 * ========================================================================== */

TEST_CASE("pct_para_duty: 0% vira duty 0", TAG_LOGICA) {
    TEST_ASSERT_EQUAL_UINT32(0, actuators_pct_para_duty(0));
}

TEST_CASE("pct_para_duty: 100% vira duty maximo", TAG_LOGICA) {
    TEST_ASSERT_EQUAL_UINT32(ACTUATORS_MOTOR_DUTY_MAX, actuators_pct_para_duty(100));
}

TEST_CASE("pct_para_duty: 50% arredonda para o mais proximo (512)", TAG_LOGICA) {
    /* 50 x 1023 / 100 = 511,5: com arredondamento, 512; com truncamento, 511.
     * O teste falha se a parcela "+ 50" da conversão for removida. */
    TEST_ASSERT_EQUAL_UINT32(512, actuators_pct_para_duty(50));
}

TEST_CASE("pct_para_duty: 1% nao some (vira duty 10)", TAG_LOGICA) {
    /* (1 x 1023 + 50) / 100 = 10. Garante que o menor degrau não se anula. */
    TEST_ASSERT_EQUAL_UINT32(10, actuators_pct_para_duty(1));
}

TEST_CASE("pct_para_duty: acima de 100 satura no maximo", TAG_LOGICA) {
    TEST_ASSERT_EQUAL_UINT32(ACTUATORS_MOTOR_DUTY_MAX, actuators_pct_para_duty(101));
    TEST_ASSERT_EQUAL_UINT32(ACTUATORS_MOTOR_DUTY_MAX, actuators_pct_para_duty(UINT8_MAX));
}

TEST_CASE("pct_para_duty: e monotonica de 0 a 100", TAG_LOGICA) {
    /* Teste de propriedade: em vez de valores isolados, verifica uma regra
     * válida em toda a faixa (aumentar o percentual nunca diminui o duty).
     * Detecta erros de arredondamento ou de estouro que testes pontuais não
     * alcançam. */
    uint32_t anterior = actuators_pct_para_duty(0);
    for (uint8_t pct = 1; pct <= ACTUATORS_PCT_MAX; pct++) {
        uint32_t atual = actuators_pct_para_duty(pct);
        TEST_ASSERT_GREATER_OR_EQUAL_UINT32(anterior, atual);
        anterior = atual;
    }
}

TEST_CASE("nivel_rele: ativo-alto liga com 1 e desliga com 0", TAG_LOGICA) {
    TEST_ASSERT_EQUAL_UINT32(1, actuators_nivel_rele(true,  true));
    TEST_ASSERT_EQUAL_UINT32(0, actuators_nivel_rele(false, true));
}

TEST_CASE("nivel_rele: ativo-baixo liga com 0 e desliga com 1", TAG_LOGICA) {
    TEST_ASSERT_EQUAL_UINT32(0, actuators_nivel_rele(true,  false));
    TEST_ASSERT_EQUAL_UINT32(1, actuators_nivel_rele(false, false));
}

/* ============================================================================
 *  GRUPO [hw]: ciclo de vida
 * ========================================================================== */

TEST_CASE("init duplo retorna INVALID_STATE", TAG_HW) {
    silenciar_log();
    ASSERT_ESP(ESP_ERR_INVALID_STATE, actuators_init());
}

TEST_CASE("deinit seguido de init permite reinicializar", TAG_HW) {
    ASSERT_ESP_OK(actuators_deinit());
    ASSERT_ESP_OK(actuators_init());
}

TEST_CASE("deinit sem init retorna INVALID_STATE", TAG_HW) {
    silenciar_log();
    ASSERT_ESP_OK(actuators_deinit());
    ASSERT_ESP(ESP_ERR_INVALID_STATE, actuators_deinit());
}

TEST_CASE("operacoes antes do init retornam INVALID_STATE", TAG_HW) {
    silenciar_log();
    ASSERT_ESP_OK(actuators_deinit());
    ASSERT_ESP(ESP_ERR_INVALID_STATE, actuators_carregador_set(true));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, actuators_motor_set_duty_pct(10));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, actuators_alerta_set(true));
    ASSERT_ESP(ESP_ERR_INVALID_STATE, actuators_desligar_tudo());
}

/* ============================================================================
 *  GRUPO [hw]: estado seguro na partida
 * ========================================================================== */

TEST_CASE("apos o init tudo esta desligado (estado seguro)", TAG_HW) {
    /* ARRANGE: `setUp` acabou de inicializar. Verificam-se o pino físico e o
     * registrador do PWM, e não valores armazenados. */
    bool ligado = true;

    /* ASSERT */
    TEST_ASSERT_EQUAL_INT(NIVEL_RELE_DESLIGADO, gpio_get_level(ACT_PIN_RELE));
    ASSERT_ESP_OK(actuators_carregador_esta_ligado(&ligado));
    TEST_ASSERT_FALSE(ligado);
    TEST_ASSERT_EQUAL_UINT32(0, duty_hw());
    TEST_ASSERT_EQUAL_INT(ACT_ALERTA_NIVEL_DESLIGADO, gpio_get_level(ACT_PIN_ALERTA));
}

/* ============================================================================
 *  GRUPO [hw]: carregador (relé)
 * ========================================================================== */

TEST_CASE("carregador_set(true) leva o pino ao nivel de ligado", TAG_HW) {
    ASSERT_ESP_OK(actuators_carregador_set(true));
    TEST_ASSERT_EQUAL_INT(NIVEL_RELE_LIGADO, gpio_get_level(ACT_PIN_RELE));
}

TEST_CASE("carregador_set(false) leva o pino ao nivel de desligado", TAG_HW) {
    /* ARRANGE: liga primeiro; do contrário o teste passaria sem efeito algum,
     * pois o estado inicial já é "desligado". */
    ASSERT_ESP_OK(actuators_carregador_set(true));

    ASSERT_ESP_OK(actuators_carregador_set(false));
    TEST_ASSERT_EQUAL_INT(NIVEL_RELE_DESLIGADO, gpio_get_level(ACT_PIN_RELE));
}

TEST_CASE("carregador_esta_ligado reflete o pino real", TAG_HW) {
    bool ligado = false;
    ASSERT_ESP_OK(actuators_carregador_set(true));
    ASSERT_ESP_OK(actuators_carregador_esta_ligado(&ligado));
    TEST_ASSERT_TRUE(ligado);

    ASSERT_ESP_OK(actuators_carregador_set(false));
    ASSERT_ESP_OK(actuators_carregador_esta_ligado(&ligado));
    TEST_ASSERT_FALSE(ligado);
}

TEST_CASE("carregador_esta_ligado com ponteiro NULL retorna INVALID_ARG", TAG_HW) {
    silenciar_log();
    ASSERT_ESP(ESP_ERR_INVALID_ARG, actuators_carregador_esta_ligado(NULL));
}

/* ============================================================================
 *  GRUPO [hw]: motor (PWM)
 * ========================================================================== */

TEST_CASE("motor_set_duty_pct aplica o duty no hardware", TAG_HW) {
    /* 60 difere do valor inicial (0) e dos extremos: detecta a ausência de gravação. */
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(60));
    TEST_ASSERT_EQUAL_UINT32(actuators_pct_para_duty(60),
        duty_hw());
}

TEST_CASE("motor_get_duty_pct devolve o ultimo valor aplicado", TAG_HW) {
    uint8_t pct = 0;
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(35));
    ASSERT_ESP_OK(actuators_motor_get_duty_pct(&pct));
    TEST_ASSERT_EQUAL_UINT8(35, pct);
}

TEST_CASE("motor aceita o limite exato de 100%", TAG_HW) {
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(100));
    TEST_ASSERT_EQUAL_UINT32(ACTUATORS_MOTOR_DUTY_MAX,
        duty_hw());
}

TEST_CASE("motor volta a zero depois de subir", TAG_HW) {
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(100));
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(0));
    TEST_ASSERT_EQUAL_UINT32(0, duty_hw());
}

TEST_CASE("motor rejeita 101% e mantem o duty anterior", TAG_HW) {
    /* ARRANGE: valor conhecido, que não pode ser sobrescrito */
    silenciar_log();
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(40));

    /* ACT + ASSERT */
    ASSERT_ESP(ESP_ERR_INVALID_ARG, actuators_motor_set_duty_pct(101));
    uint8_t pct = 0;
    ASSERT_ESP_OK(actuators_motor_get_duty_pct(&pct));
    TEST_ASSERT_EQUAL_UINT8(40, pct);
    TEST_ASSERT_EQUAL_UINT32(actuators_pct_para_duty(40),
        duty_hw());
}

TEST_CASE("motor_get_duty_pct com ponteiro NULL retorna INVALID_ARG", TAG_HW) {
    silenciar_log();
    ASSERT_ESP(ESP_ERR_INVALID_ARG, actuators_motor_get_duty_pct(NULL));
}

/* ============================================================================
 *  GRUPO [hw]: alerta
 * ========================================================================== */

TEST_CASE("alerta_set liga e desliga o pino", TAG_HW) {
    ASSERT_ESP_OK(actuators_alerta_set(true));
    TEST_ASSERT_EQUAL_INT(ACT_ALERTA_NIVEL_LIGADO, gpio_get_level(ACT_PIN_ALERTA));

    ASSERT_ESP_OK(actuators_alerta_set(false));
    TEST_ASSERT_EQUAL_INT(ACT_ALERTA_NIVEL_DESLIGADO, gpio_get_level(ACT_PIN_ALERTA));
}

/* ============================================================================
 *  GRUPO [hw]: independência e estado seguro
 * ========================================================================== */

TEST_CASE("atuadores sao independentes entre si", TAG_HW) {
    /* Comandar o carregador não pode afetar o motor nem o alerta (detecta,
     * por exemplo, canal ou pino trocado). */
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(70));
    ASSERT_ESP_OK(actuators_alerta_set(true));

    ASSERT_ESP_OK(actuators_carregador_set(true));

    TEST_ASSERT_EQUAL_UINT32(actuators_pct_para_duty(70),
        duty_hw());
    TEST_ASSERT_EQUAL_INT(ACT_ALERTA_NIVEL_LIGADO, gpio_get_level(ACT_PIN_ALERTA));
}

TEST_CASE("desligar_tudo leva os tres atuadores ao estado seguro", TAG_HW) {
    /* ARRANGE: liga os três atuadores */
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(80));
    ASSERT_ESP_OK(actuators_carregador_set(true));
    ASSERT_ESP_OK(actuators_alerta_set(true));

    /* ACT */
    ASSERT_ESP_OK(actuators_desligar_tudo());

    /* ASSERT: os três, lidos no hardware */
    TEST_ASSERT_EQUAL_UINT32(0, duty_hw());
    TEST_ASSERT_EQUAL_INT(NIVEL_RELE_DESLIGADO, gpio_get_level(ACT_PIN_RELE));
    TEST_ASSERT_EQUAL_INT(ACT_ALERTA_NIVEL_DESLIGADO, gpio_get_level(ACT_PIN_ALERTA));
}

TEST_CASE("deinit deixa o rele e o motor desligados", TAG_HW) {
    /* Garante que a liberação do módulo nunca deixa o relé ligado. */
    ASSERT_ESP_OK(actuators_carregador_set(true));
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(50));

    ASSERT_ESP_OK(actuators_deinit());

    TEST_ASSERT_EQUAL_INT(NIVEL_RELE_DESLIGADO, gpio_get_level(ACT_PIN_RELE));
    TEST_ASSERT_EQUAL_UINT32(0, duty_hw());
}

/* ============================================================================
 *  GRUPO [logica]: rampa por software
 * ========================================================================== */

TEST_CASE("rampa_passo: sobe no maximo passo_pct por chamada", TAG_LOGICA) {
    TEST_ASSERT_EQUAL_UINT8(15, actuators_rampa_proximo_passo(10, 100, 5));
}

TEST_CASE("rampa_passo: desce no maximo passo_pct por chamada", TAG_LOGICA) {
    TEST_ASSERT_EQUAL_UINT8(45, actuators_rampa_proximo_passo(50, 0, 5));
}

TEST_CASE("rampa_passo: nao ultrapassa o alvo subindo", TAG_LOGICA) {
    TEST_ASSERT_EQUAL_UINT8(100, actuators_rampa_proximo_passo(98, 100, 5));
}

TEST_CASE("rampa_passo: nao ultrapassa o alvo descendo (sem underflow)", TAG_LOGICA) {
    /* Em `uint8_t`, 2 - 5 resultaria em 253: é o defeito que este teste impede. */
    TEST_ASSERT_EQUAL_UINT8(0, actuators_rampa_proximo_passo(2, 0, 5));
}

TEST_CASE("rampa_passo: atual igual ao alvo devolve o alvo", TAG_LOGICA) {
    TEST_ASSERT_EQUAL_UINT8(40, actuators_rampa_proximo_passo(40, 40, 5));
}

TEST_CASE("rampa_passo: passo 0 vai direto ao alvo", TAG_LOGICA) {
    TEST_ASSERT_EQUAL_UINT8(80, actuators_rampa_proximo_passo(10, 80, 0));
}

TEST_CASE("rampa_passo: valores acima de 100 sao saturados", TAG_LOGICA) {
    TEST_ASSERT_EQUAL_UINT8(100, actuators_rampa_proximo_passo(250, 255, 10));
}

TEST_CASE("rampa_passo: converge ao alvo em passos finitos", TAG_LOGICA) {
    /* Propriedade: de 0 a 100 com passo 7, o alvo é atingido em
     * ceil(100 / 7) = 15 passos, sem recuo no caminho. */
    uint8_t duty = 0;
    uint8_t anterior = 0;
    int passos = 0;
    while (duty != 100 && passos < 100) {      /* teto: impede laço infinito em caso de defeito */
        duty = actuators_rampa_proximo_passo(duty, 100, 7);
        TEST_ASSERT_GREATER_OR_EQUAL_UINT8(anterior, duty);
        anterior = duty;
        passos++;
    }
    TEST_ASSERT_EQUAL_UINT8(100, duty);
    TEST_ASSERT_EQUAL_INT(15, passos);
}

/*
 * ============================================================================
 *  COMPORTAMENTO ESPERADO EM EXECUÇÃO
 * ============================================================================
 *  1. O menu do Unity lista 35 testes. Recomenda-se executar primeiro
 *     `[logica]` (nenhum efeito físico), depois `[hw]` e por fim `*`.
 *  2. Durante os testes `[hw]`, com os módulos conectados, ouvem-se os
 *     cliques do relé, o buzzer soa por instantes e o LED verde acende e
 *     apaga.
 *  3. Resultado final esperado: "N Tests 0 Failures 0 Ignored / OK".
 *  4. Falha nos testes de nível do relé: conferir
 *     `CONFIG_BIKE_RELE_ATIVO_ALTO` no menuconfig.
 *  5. Falha de `actuators_init` com erro de GPIO: conferir se algum pino do
 *     menuconfig é exclusivamente de entrada (34 a 39).
 *
 * ============================================================================
 *  RESTRIÇÕES E CUIDADOS DE USO
 * ============================================================================
 *  1. Verificar o valor armazenado em vez do hardware permite que o teste
 *     passe com o pino errado; por isso os testes leem o pino e o LEDC.
 *  2. Um teste de "desligar" sem ligar antes não prova nada, pois o estado
 *     inicial já é desligado; por isso as etapas ARRANGE ligam primeiro.
 *  3. Um pino do menuconfig coincidente com o de outro periférico (UART,
 *     flash) pode passar nos testes e travar a placa: o `_Static_assert` de
 *     actuators.c detecta apenas colisões entre atuadores.
 *  4. O módulo de relé não deve estar ligado a uma carga real durante os
 *     testes.
 *  5. Todo TEST_CASE deve ter a tag `[hw]` ou `[logica]`; sem ela perde-se a
 *     possibilidade de executar o grupo sem hardware.
 * ============================================================================
 */
