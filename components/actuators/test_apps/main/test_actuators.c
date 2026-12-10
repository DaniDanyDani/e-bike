/*
 * ============================================================================
 *  test_actuators.c  -  Testes unitários do componente actuators
 * ============================================================================
 *  PAPEL: provar cada feature pública do actuators de forma isolada.
 *
 *  DOIS GRUPOS
 *    [logica] funções puras: não tocam em hardware.
 *    [hw]     leem o pino/LEDC de volta (precisam da placa, não de periféricos).
 *
 *  PADRÃO: ARRANGE -> ACT -> ASSERT. Fixture setUp/tearDown garante isolamento.
 *  O QUE OBSERVAR, ARMADILHAS e EXERCÍCIO: final do arquivo.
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

#define TAG_LOGICA  "[actuators][logica]"
#define TAG_HW      "[actuators][hw]"

/* Espera o PWM completar pelo menos um ciclo antes de ler o duty.
 * 2 ticks (>= 10 ms com tick de 10 ms) cobrem com folga um ciclo de 5 kHz
 * (200 us) e até o mínimo configurável de 100 Hz (10 ms). */
#define PWM_PROPAGACAO_TICKS  2

static uint32_t duty_hw(void)
{
    vTaskDelay(PWM_PROPAGACAO_TICKS);
    return ledc_get_duty(ACT_MOTOR_LEDC_MODE, ACT_MOTOR_LEDC_CANAL);
}

/* Mesma proteção do teste anterior: o macro avalia a expressão UMA vez.
 * (Lição do bug do contador: argumento com efeito colateral + macro que usa
 * o parâmetro duas vezes = chamada executada duas vezes.) */
#define ASSERT_ESP(esperado, expressao)                                        \
    do {                                                                       \
        esp_err_t err_assert_ = (expressao);                                   \
        TEST_ASSERT_EQUAL_MESSAGE((esperado), err_assert_,                     \
                                  esp_err_to_name(err_assert_));               \
    } while (0)
#define ASSERT_ESP_OK(expressao)  ASSERT_ESP(ESP_OK, (expressao))

/* Nível esperado do pino do relé para ligado/desligado, com a polaridade
 * REAL configurada. Usa a função pura já testada no grupo [logica]. */
#define NIVEL_RELE_LIGADO     actuators_nivel_rele(true,  ACTUATORS_RELE_ATIVO_ALTO)
#define NIVEL_RELE_DESLIGADO  actuators_nivel_rele(false, ACTUATORS_RELE_ATIVO_ALTO)

/* ============================ FIXTURE ===================================== */
void setUp(void)
{
    (void)actuators_deinit();            /* garante partida limpa; erro ignorado de propósito */
    ESP_ERROR_CHECK(actuators_init());
}

void tearDown(void)
{
    (void)actuators_deinit();            /* deixa os atuadores em estado seguro */
    esp_log_level_set("actuators", ESP_LOG_INFO);
}

/* Erros provocados de propósito geram ESP_LOGE; silenciamos nesses testes. */
static void silenciar_log(void)
{
    esp_log_level_set("actuators", ESP_LOG_NONE);
}

/* ============================================================================
 *  GRUPO [logica]: funções puras
 * ========================================================================== */

TEST_CASE("pct_para_duty: 0% vira duty 0", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL_UINT32(0, actuators_pct_para_duty(0));
}

TEST_CASE("pct_para_duty: 100% vira duty maximo", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL_UINT32(ACTUATORS_MOTOR_DUTY_MAX, actuators_pct_para_duty(100));
}

TEST_CASE("pct_para_duty: 50% arredonda para o mais proximo (512)", TAG_LOGICA)
{
    /* 50 * 1023 / 100 = 511,5. Arredondando: 512. Truncando: 511.
     * Este teste FALHA se alguém "simplificar" e remover o "+ 50". */
    TEST_ASSERT_EQUAL_UINT32(512, actuators_pct_para_duty(50));
}

TEST_CASE("pct_para_duty: 1% nao some (vira duty 10)", TAG_LOGICA)
{
    /* (1*1023 + 50) / 100 = 10. Garante que o menor degrau não colapsa em 0. */
    TEST_ASSERT_EQUAL_UINT32(10, actuators_pct_para_duty(1));
}

TEST_CASE("pct_para_duty: acima de 100 satura no maximo", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL_UINT32(ACTUATORS_MOTOR_DUTY_MAX, actuators_pct_para_duty(101));
    TEST_ASSERT_EQUAL_UINT32(ACTUATORS_MOTOR_DUTY_MAX, actuators_pct_para_duty(UINT8_MAX));
}

TEST_CASE("pct_para_duty: e monotonica de 0 a 100", TAG_LOGICA)
{
    /* Teste de PROPRIEDADE: em vez de conferir valores soltos, verifica uma
     * regra geral que vale para toda a faixa: aumentar o pct nunca pode
     * diminuir o duty. Pega erros de arredondamento/overflow que testes
     * pontuais não veem. */
    uint32_t anterior = actuators_pct_para_duty(0);
    for (uint8_t pct = 1; pct <= ACTUATORS_PCT_MAX; pct++) {
        uint32_t atual = actuators_pct_para_duty(pct);
        TEST_ASSERT_GREATER_OR_EQUAL_UINT32(anterior, atual);
        anterior = atual;
    }
}

TEST_CASE("nivel_rele: ativo-alto liga com 1 e desliga com 0", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL_UINT32(1, actuators_nivel_rele(true,  true));
    TEST_ASSERT_EQUAL_UINT32(0, actuators_nivel_rele(false, true));
}

TEST_CASE("nivel_rele: ativo-baixo liga com 0 e desliga com 1", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL_UINT32(0, actuators_nivel_rele(true,  false));
    TEST_ASSERT_EQUAL_UINT32(1, actuators_nivel_rele(false, false));
}

/* ============================================================================
 *  GRUPO [hw]: ciclo de vida
 * ========================================================================== */

TEST_CASE("init duplo retorna INVALID_STATE", TAG_HW)
{
    silenciar_log();
    ASSERT_ESP(ESP_ERR_INVALID_STATE, actuators_init());
}

TEST_CASE("deinit seguido de init permite reinicializar", TAG_HW)
{
    ASSERT_ESP_OK(actuators_deinit());
    ASSERT_ESP_OK(actuators_init());
}

TEST_CASE("deinit sem init retorna INVALID_STATE", TAG_HW)
{
    silenciar_log();
    ASSERT_ESP_OK(actuators_deinit());
    ASSERT_ESP(ESP_ERR_INVALID_STATE, actuators_deinit());
}

TEST_CASE("operacoes antes do init retornam INVALID_STATE", TAG_HW)
{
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

TEST_CASE("apos o init tudo esta desligado (estado seguro)", TAG_HW)
{
    /* ARRANGE: setUp acabou de inicializar. Verificamos o PINO FÍSICO e o
     * registrador do PWM, não os "valores guardados". */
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

TEST_CASE("carregador_set(true) leva o pino ao nivel de ligado", TAG_HW)
{
    ASSERT_ESP_OK(actuators_carregador_set(true));
    TEST_ASSERT_EQUAL_INT(NIVEL_RELE_LIGADO, gpio_get_level(ACT_PIN_RELE));
}

TEST_CASE("carregador_set(false) leva o pino ao nivel de desligado", TAG_HW)
{
    /* ARRANGE: liga primeiro, senão o teste passaria sem ter feito nada
     * (o estado inicial já é "desligado"). */
    ASSERT_ESP_OK(actuators_carregador_set(true));

    ASSERT_ESP_OK(actuators_carregador_set(false));
    TEST_ASSERT_EQUAL_INT(NIVEL_RELE_DESLIGADO, gpio_get_level(ACT_PIN_RELE));
}

TEST_CASE("carregador_esta_ligado reflete o pino real", TAG_HW)
{
    bool ligado = false;
    ASSERT_ESP_OK(actuators_carregador_set(true));
    ASSERT_ESP_OK(actuators_carregador_esta_ligado(&ligado));
    TEST_ASSERT_TRUE(ligado);

    ASSERT_ESP_OK(actuators_carregador_set(false));
    ASSERT_ESP_OK(actuators_carregador_esta_ligado(&ligado));
    TEST_ASSERT_FALSE(ligado);
}

TEST_CASE("carregador_esta_ligado com ponteiro NULL retorna INVALID_ARG", TAG_HW)
{
    silenciar_log();
    ASSERT_ESP(ESP_ERR_INVALID_ARG, actuators_carregador_esta_ligado(NULL));
}

/* ============================================================================
 *  GRUPO [hw]: motor (PWM)
 * ========================================================================== */

TEST_CASE("motor_set_duty_pct aplica o duty no hardware", TAG_HW)
{
    /* 60 é distinto do valor inicial (0) e de extremos: pega "não gravou". */
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(60));
    TEST_ASSERT_EQUAL_UINT32(actuators_pct_para_duty(60),
                             duty_hw());
}

TEST_CASE("motor_get_duty_pct devolve o ultimo valor aplicado", TAG_HW)
{
    uint8_t pct = 0;
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(35));
    ASSERT_ESP_OK(actuators_motor_get_duty_pct(&pct));
    TEST_ASSERT_EQUAL_UINT8(35, pct);
}

TEST_CASE("motor aceita o limite exato de 100%", TAG_HW)
{
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(100));
    TEST_ASSERT_EQUAL_UINT32(ACTUATORS_MOTOR_DUTY_MAX,
                             duty_hw());
}

TEST_CASE("motor volta a zero depois de subir", TAG_HW)
{
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(100));
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(0));
    TEST_ASSERT_EQUAL_UINT32(0, duty_hw());
}

TEST_CASE("motor rejeita 101% e mantem o duty anterior", TAG_HW)
{
    /* ARRANGE: valor conhecido que NÃO pode ser sobrescrito */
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

TEST_CASE("motor_get_duty_pct com ponteiro NULL retorna INVALID_ARG", TAG_HW)
{
    silenciar_log();
    ASSERT_ESP(ESP_ERR_INVALID_ARG, actuators_motor_get_duty_pct(NULL));
}

/* ============================================================================
 *  GRUPO [hw]: alerta
 * ========================================================================== */

TEST_CASE("alerta_set liga e desliga o pino", TAG_HW)
{
    ASSERT_ESP_OK(actuators_alerta_set(true));
    TEST_ASSERT_EQUAL_INT(ACT_ALERTA_NIVEL_LIGADO, gpio_get_level(ACT_PIN_ALERTA));

    ASSERT_ESP_OK(actuators_alerta_set(false));
    TEST_ASSERT_EQUAL_INT(ACT_ALERTA_NIVEL_DESLIGADO, gpio_get_level(ACT_PIN_ALERTA));
}

/* ============================================================================
 *  GRUPO [hw]: independência e estado seguro
 * ========================================================================== */

TEST_CASE("atuadores sao independentes entre si", TAG_HW)
{
    /* Mexer no carregador não pode afetar motor nem alerta (ex.: bug de
     * canal/pino trocado). */
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(70));
    ASSERT_ESP_OK(actuators_alerta_set(true));

    ASSERT_ESP_OK(actuators_carregador_set(true));

    TEST_ASSERT_EQUAL_UINT32(actuators_pct_para_duty(70),
                             duty_hw());
    TEST_ASSERT_EQUAL_INT(ACT_ALERTA_NIVEL_LIGADO, gpio_get_level(ACT_PIN_ALERTA));
}

TEST_CASE("desligar_tudo leva os tres atuadores ao estado seguro", TAG_HW)
{
    /* ARRANGE: liga tudo */
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(80));
    ASSERT_ESP_OK(actuators_carregador_set(true));
    ASSERT_ESP_OK(actuators_alerta_set(true));

    /* ACT */
    ASSERT_ESP_OK(actuators_desligar_tudo());

    /* ASSERT: nos três, olhando o hardware */
    TEST_ASSERT_EQUAL_UINT32(0, duty_hw());
    TEST_ASSERT_EQUAL_INT(NIVEL_RELE_DESLIGADO, gpio_get_level(ACT_PIN_RELE));
    TEST_ASSERT_EQUAL_INT(ACT_ALERTA_NIVEL_DESLIGADO, gpio_get_level(ACT_PIN_ALERTA));
}

TEST_CASE("deinit deixa o rele e o motor desligados", TAG_HW)
{
    /* Garante que liberar o módulo NUNCA deixa o relé ligado. */
    ASSERT_ESP_OK(actuators_carregador_set(true));
    ASSERT_ESP_OK(actuators_motor_set_duty_pct(50));

    ASSERT_ESP_OK(actuators_deinit());

    TEST_ASSERT_EQUAL_INT(NIVEL_RELE_DESLIGADO, gpio_get_level(ACT_PIN_RELE));
    TEST_ASSERT_EQUAL_UINT32(0, duty_hw());
}

TEST_CASE("rampa_passo: sobe no maximo passo_pct por chamada", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL_UINT8(15, actuators_rampa_proximo_passo(10, 100, 5));
}

TEST_CASE("rampa_passo: desce no maximo passo_pct por chamada", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL_UINT8(45, actuators_rampa_proximo_passo(50, 0, 5));
}

TEST_CASE("rampa_passo: nao ultrapassa o alvo subindo", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL_UINT8(100, actuators_rampa_proximo_passo(98, 100, 5));
}

TEST_CASE("rampa_passo: nao ultrapassa o alvo descendo (sem underflow)", TAG_LOGICA)
{
    /* Com uint8_t, 2 - 5 viraria 253: é o bug que este teste protege. */
    TEST_ASSERT_EQUAL_UINT8(0, actuators_rampa_proximo_passo(2, 0, 5));
}

TEST_CASE("rampa_passo: atual igual ao alvo devolve o alvo", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL_UINT8(40, actuators_rampa_proximo_passo(40, 40, 5));
}

TEST_CASE("rampa_passo: passo 0 vai direto ao alvo", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL_UINT8(80, actuators_rampa_proximo_passo(10, 80, 0));
}

TEST_CASE("rampa_passo: valores acima de 100 sao saturados", TAG_LOGICA)
{
    TEST_ASSERT_EQUAL_UINT8(100, actuators_rampa_proximo_passo(250, 255, 10));
}

TEST_CASE("rampa_passo: converge ao alvo em passos finitos", TAG_LOGICA)
{
    /* Propriedade: 0 -> 100 com passo 7 chega em ceil(100/7) = 15 passos e
     * nunca recua no caminho. */
    uint8_t duty = 0;
    uint8_t anterior = 0;
    int passos = 0;
    while (duty != 100 && passos < 100) {      /* teto: evita laço infinito se houver bug */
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
 *  O QUE OBSERVAR AO RODAR
 * ============================================================================
 *  1. Menu: ~28 testes. Rode  [logica]  primeiro (não mexe em nada físico),
 *     depois  [hw]  e por fim  *.
 *  2. Nos testes [hw] você DEVE ouvir/ver: cliques do relé, o buzzer
 *     bipando por instantes e o LED verde acendendo/apagando.
 *  3. Resultado final esperado: "N Tests 0 Failures 0 Ignored / OK".
 *  4. Falha em "ativo-alto/baixo": confira CONFIG_BIKE_RELE_ATIVO_ALTO.
 *  5. "init" falhando com erro de GPIO: confira se algum pino do menuconfig é
 *     de entrada apenas (34-39).
 *
 * ============================================================================
 *  ARMADILHAS COMUNS
 * ============================================================================
 *  1. Testar o ESTADO GUARDADO em vez do hardware: o teste passa mesmo com
 *     o pino errado. Aqui leia sempre o pino/LEDC.
 *  2. Teste de "desligar" sem ligar antes: passa sem provar nada, pois o
 *     estado inicial já é desligado (por isso os ARRANGE ligam primeiro).
 *  3. Pino do menuconfig igual ao de outro periférico (UART, flash): o
 *     teste pode passar e a placa travar. O _Static_assert só pega colisão
 *     ENTRE atuadores.
 *  4. Módulo de relé ligado à carga real durante o teste: sempre desconecte.
 *  5. Esquecer o "[hw]"/"[logica]" nas tags: perde-se a capacidade de rodar
 *     o grupo sem hardware.
 *
 * ============================================================================
 *  EXERCÍCIO SUGERIDO
 * ============================================================================
 *  Mude no menuconfig o relé para "ativo-baixo" e rode todos os testes:
 *  quais continuam passando e por quê? (Dica: os [hw] usam
 *  actuators_nivel_rele com a polaridade configurada.) Depois escreva um
 *  teste que falharia se alguém trocasse ACT_PIN_ALERTA por ACT_PIN_MOTOR
 *  dentro de actuators_alerta_set. Qual teste atual já detectaria?
 * ============================================================================
 */