/*
 * ============================================================================
 *  actuators_private.h  -  Constantes internas do componente actuators
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Reúne as constantes de hardware usadas por actuators.c (pinos, níveis
 *    do alerta, modo, timer e canal do LEDC, polaridade do PWM). A pasta
 *    private_include/ é registrada como PRIV_INCLUDE_DIRS no CMakeLists.txt
 *    do componente; outros componentes não a enxergam. O app de teste do
 *    componente a inclui explicitamente (test_apps/main/CMakeLists.txt) para
 *    ler de volta o pino e o duty e confirmar o efeito físico de cada comando.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhum; apenas definições de macros.
 *
 *  RECURSOS COMPARTILHADOS
 *    Nenhum (somente constantes de compilação).
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Incluído por actuators.c e por test_apps/main/test_actuators.c.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    Não deve ser incluído por outros componentes: o acesso aos atuadores
 *    ocorre exclusivamente pela API de actuators.h.
 * ============================================================================
 */
#pragma once

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "sdkconfig.h"
#include "actuators.h"

/* ---------------------------------------------------------------------------
 * Pinos dos atuadores, vindos do menuconfig (Kconfig.projbuild do
 * componente). Valores padrão: relé 23, motor 22, alerta 21. A coincidência
 * entre dois deles é barrada por `_Static_assert` em actuators.c; a
 * coincidência com pinos de outros componentes, em main.c.
 * ------------------------------------------------------------------------- */
#define ACT_PIN_RELE     ((gpio_num_t)CONFIG_BIKE_GPIO_RELE_CARREGADOR)
#define ACT_PIN_MOTOR    ((gpio_num_t)CONFIG_BIKE_GPIO_MOTOR_PWM)
#define ACT_PIN_ALERTA   ((gpio_num_t)CONFIG_BIKE_GPIO_ALERTA)

/* ---------------------------------------------------------------------------
 * Níveis lógicos do alerta. Origem: o buzzer ativo KY-012 soa com nível alto
 * no pino de sinal; por isso 1 = ligado e 0 = desligado.
 * ------------------------------------------------------------------------- */
#define ACT_ALERTA_NIVEL_LIGADO      1U
#define ACT_ALERTA_NIVEL_DESLIGADO   0U

/* ---------------------------------------------------------------------------
 * Recursos do LEDC (controlador de PWM) usados pelo motor.
 *
 * Justificativa de projeto:
 *   - `LEDC_LOW_SPEED_MODE`: único modo presente em todos os chips da família
 *     ESP32. O ESP32 clássico também oferece `LEDC_HIGH_SPEED_MODE`, mas o
 *     uso do modo comum mantém o código portável entre chips.
 *   - Timer 0 e canal 0: escolha arbitrária; basta um par livre. Nenhum outro
 *     componente do projeto usa o LEDC.
 * ------------------------------------------------------------------------- */
#define ACT_MOTOR_LEDC_MODE      LEDC_LOW_SPEED_MODE
#define ACT_MOTOR_LEDC_TIMER     LEDC_TIMER_0
#define ACT_MOTOR_LEDC_CANAL     LEDC_CHANNEL_0

/* ---------------------------------------------------------------------------
 * Inversão elétrica da saída PWM do motor, derivada da opção
 * `CONFIG_BIKE_MOTOR_PWM_INVERTIDO`: 1 para LED ativo-baixo (ânodo comum),
 * 0 caso contrário. Aplicada em `flags.output_invert` do canal LEDC; não
 * altera a lógica do firmware (0 % continua significando motor parado).
 * ------------------------------------------------------------------------- */
#ifdef CONFIG_BIKE_MOTOR_PWM_INVERTIDO
#define ACT_MOTOR_INVERTIDO   1
#else
#define ACT_MOTOR_INVERTIDO   0
#endif
