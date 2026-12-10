/*
 * sensors_private.h - constantes INTERNAS (fora de INCLUDE_DIRS). Só o
 * sensors.c e o app de teste enxergam.
 */
#pragma once

#include "driver/gpio.h"
#include "sdkconfig.h"
#include "sensors.h"

#define SENS_PIN_INCLINACAO   ((gpio_num_t)CONFIG_BIKE_GPIO_INCLINACAO)
#define SENS_PIN_NTC          (CONFIG_BIKE_GPIO_NTC_ADC)   /* int: formato de adc_oneshot_io_to_channel */

#ifdef CONFIG_BIKE_INCLINACAO_PULLUP_INTERNO
#define SENS_INCL_PULLUP      true
#else
#define SENS_INCL_PULLUP      false
#endif

/* Janela de tensão considerada VÁLIDA na saída do divisor.
 * MEDIDO na bancada: com o pino do NTC aberto o ADC leu ~142 mV, então o
 * mínimo precisa ficar bem acima disso (250 mV, com folga para o ruído).
 * Custo: com 10k/10k e o NTC no lado alto, a menor temperatura medível
 * passa a ser cerca de -22 C. Aceitável aqui (motor/bateria); se um dia
 * precisar medir mais frio, esta janela deve ser rediscutida.
 * Perto do máximo o ADC também satura, por isso 3100 mV. */
#define SENS_ADC_MV_MIN_VALIDO   250.0f
#define SENS_ADC_MV_MAX_VALIDO   3100.0f

/* Vref nominal da ESP32, usada pela calibração SÓ se o eFuse de calibração
 * da placa não estiver gravado (ver doc do esquema line fitting). */
#define SENS_ADC_VREF_PADRAO_MV  1100U

/* ---- Sensores por interrupção (sensors_irq.c) ---- */
#define SENS_PIN_FREIO   ((gpio_num_t)CONFIG_BIKE_GPIO_FREIO)
#define SENS_PIN_BOTAO   ((gpio_num_t)CONFIG_BIKE_GPIO_BOTAO_ASSIST)
#define SENS_PIN_HALL    ((gpio_num_t)CONFIG_BIKE_GPIO_HALL)

#ifdef CONFIG_BIKE_FREIO_ATIVO_ALTO
#define SENS_FREIO_ATIVO_ALTO   true
#else
#define SENS_FREIO_ATIVO_ALTO   false
#endif
#ifdef CONFIG_BIKE_BOTAO_ATIVO_ALTO
#define SENS_BOTAO_ATIVO_ALTO   true
#else
#define SENS_BOTAO_ATIVO_ALTO   false
#endif
#ifdef CONFIG_BIKE_FREIO_PULLUP_INTERNO
#define SENS_FREIO_PULLUP       true
#else
#define SENS_FREIO_PULLUP       false
#endif
#ifdef CONFIG_BIKE_BOTAO_PULLUP_INTERNO
#define SENS_BOTAO_PULLUP       true
#else
#define SENS_BOTAO_PULLUP       false
#endif
#ifdef CONFIG_BIKE_HALL_PULLUP_INTERNO
#define SENS_HALL_PULLUP        true
#else
#define SENS_HALL_PULLUP        false
#endif
#ifdef CONFIG_BIKE_HALL_BORDA_DESCIDA
#define SENS_HALL_BORDA_DESCIDA true
#define SENS_HALL_INTR          GPIO_INTR_NEGEDGE
#else
#define SENS_HALL_BORDA_DESCIDA false
#define SENS_HALL_INTR          GPIO_INTR_POSEDGE
#endif

/* Janelas em microssegundos (esp_timer_get_time devolve us). */
#define SENS_FREIO_JANELA_US    ((int64_t)CONFIG_BIKE_FREIO_DEBOUNCE_MS * 1000)
#define SENS_BOTAO_JANELA_US    ((int64_t)CONFIG_BIKE_BOTAO_DEBOUNCE_MS * 1000)
#define SENS_HALL_JANELA_US     ((int64_t)CONFIG_BIKE_HALL_DEBOUNCE_MS * 1000)