#pragma once

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "sdkconfig.h"
#include "actuators.h"

/* Pinos vindos do menuconfig */
#define ACT_PIN_RELE     ((gpio_num_t)CONFIG_BIKE_GPIO_RELE_CARREGADOR)
#define ACT_PIN_MOTOR    ((gpio_num_t)CONFIG_BIKE_GPIO_MOTOR_PWM)
#define ACT_PIN_ALERTA   ((gpio_num_t)CONFIG_BIKE_GPIO_ALERTA)

/* Alerta: buzzer ativo liga com nível alto (KY-012) */
#define ACT_ALERTA_NIVEL_LIGADO      1U
#define ACT_ALERTA_NIVEL_DESLIGADO   0U

/* LEDC do motor.
 * LOW_SPEED_MODE: único modo existente em TODOS os chips ESP32 (o classic
 * também tem HIGH_SPEED, mas usar o comum mantém o código portável).
 * Timer e canal 0 são arbitrários: só precisamos de um par livre. */
#define ACT_MOTOR_LEDC_MODE      LEDC_LOW_SPEED_MODE
#define ACT_MOTOR_LEDC_TIMER     LEDC_TIMER_0
#define ACT_MOTOR_LEDC_CANAL     LEDC_CHANNEL_0

#ifdef CONFIG_BIKE_MOTOR_PWM_INVERTIDO
#define ACT_MOTOR_INVERTIDO   1
#else
#define ACT_MOTOR_INVERTIDO   0
#endif