/*
 * ============================================================================
 *  sensors_private.h  -  Constantes internas do componente sensors
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Reúne as constantes de hardware usadas por sensors.c e sensors_irq.c
 *    (pinos, polaridades, resistores internos, tipo de borda do Hall,
 *    janelas anti-ressalto, janela de tensão válida do ADC e Vref padrão).
 *    A pasta private_include/ é registrada como PRIV_INCLUDE_DIRS no
 *    CMakeLists.txt do componente; outros componentes não a enxergam. O app
 *    de teste do componente a inclui explicitamente
 *    (test_apps/main/CMakeLists.txt) para acionar os pinos em laço de
 *    retorno e verificar os limites da janela de tensão.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhum; apenas definições de macros.
 *
 *  RECURSOS COMPARTILHADOS
 *    Nenhum (somente constantes de compilação).
 *
 *  INTERFACE COM OS DEMAIS MÓDULOS
 *    Incluído por sensors.c, sensors_irq.c, test_apps/main/test_sensors.c e
 *    test_apps/main/test_sensors_irq.c.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    Não deve ser incluído por outros componentes: o acesso aos sensores
 *    ocorre exclusivamente pelas APIs de sensors.h e sensors_irq.h.
 * ============================================================================
 */
#pragma once

#include "driver/gpio.h"
#include "sdkconfig.h"
#include "sensors.h"

/* ---------------------------------------------------------------------------
 * Pinos dos sensores lidos por consulta periódica, vindos do menuconfig
 * (padrões: inclinação 33, sensor de temperatura 34). `SENS_PIN_NTC` é
 * mantido como `int`, formato esperado por `adc_oneshot_io_to_channel`.
 * ------------------------------------------------------------------------- */
#define SENS_PIN_INCLINACAO   ((gpio_num_t)CONFIG_BIKE_GPIO_INCLINACAO)
#define SENS_PIN_NTC          (CONFIG_BIKE_GPIO_NTC_ADC)   /* int: formato de adc_oneshot_io_to_channel */

/* Pull-up interno no pino da inclinação (`CONFIG_BIKE_INCLINACAO_PULLUP_INTERNO`). */
#ifdef CONFIG_BIKE_INCLINACAO_PULLUP_INTERNO
#define SENS_INCL_PULLUP      true
#else
#define SENS_INCL_PULLUP      false
#endif

/* ---------------------------------------------------------------------------
 * Janela de tensão considerada válida na entrada analógica, em mV. Fora dela,
 * `sensors_temperatura_ler` devolve ESP_ERR_INVALID_RESPONSE.
 *
 * Origem do mínimo (250 mV): com o pino do sensor em aberto, o ADC indicou
 * cerca de 142 mV em medição; o mínimo foi fixado bem acima desse valor, com
 * folga para o ruído (o teste de regressão "adc_mv_valido: REGRESSAO 142 mV"
 * protege essa escolha). Custo: com resistor fixo e R0 de 10 kΩ, Beta de
 * 3950 K e o NTC no lado alto, a menor temperatura mensurável passa a ser
 * cerca de -22 °C, aceitável para motor e bateria; a medição de temperaturas
 * menores exigiria rever esta janela.
 * Origem do máximo (3100 mV): próximo ao limite superior o ADC satura.
 *
 * A janela é única e vale também para o LM35 (`CONFIG_BIKE_TEMP_SENSOR_LM35`);
 * com 10 mV/°C, o mínimo de 250 mV corresponde a 25 °C, e temperaturas abaixo
 * desse valor são rejeitadas como leitura inválida.
 * ------------------------------------------------------------------------- */
#define SENS_ADC_MV_MIN_VALIDO   250.0f
#define SENS_ADC_MV_MAX_VALIDO   3100.0f

/* ---------------------------------------------------------------------------
 * Vref nominal do ADC do ESP32 (1100 mV, documentação do ESP-IDF), usada
 * pela calibração (esquema *line fitting*) somente se os eFuses de
 * calibração da placa não estiverem gravados.
 * ------------------------------------------------------------------------- */
#define SENS_ADC_VREF_PADRAO_MV  1100U

/* ---------------------------------------------------------------------------
 * Sensores lidos por interrupção (sensors_irq.c).
 * Pinos vindos do menuconfig (padrões: freio 27, botão 25, Hall 26).
 * ------------------------------------------------------------------------- */
#define SENS_PIN_FREIO   ((gpio_num_t)CONFIG_BIKE_GPIO_FREIO)
#define SENS_PIN_BOTAO   ((gpio_num_t)CONFIG_BIKE_GPIO_BOTAO_ASSIST)
#define SENS_PIN_HALL    ((gpio_num_t)CONFIG_BIKE_GPIO_HALL)

/* ---------------------------------------------------------------------------
 * Polaridades e resistores internos, derivados das opções booleanas do
 * menuconfig (`CONFIG_BIKE_FREIO_ATIVO_ALTO`, `CONFIG_BIKE_BOTAO_ATIVO_ALTO`,
 * `CONFIG_BIKE_*_PULLUP_INTERNO`). Uma opção booleana desmarcada não gera
 * macro no sdkconfig.h; por isso cada valor é convertido em true/false.
 * ------------------------------------------------------------------------- */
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
/* Borda contada pelo Hall (`CONFIG_BIKE_HALL_BORDA_DESCIDA`) e tipo de
 * interrupção correspondente no driver GPIO. */
#ifdef CONFIG_BIKE_HALL_BORDA_DESCIDA
#define SENS_HALL_BORDA_DESCIDA true
#define SENS_HALL_INTR          GPIO_INTR_NEGEDGE
#else
#define SENS_HALL_BORDA_DESCIDA false
#define SENS_HALL_INTR          GPIO_INTR_POSEDGE
#endif

/* ---------------------------------------------------------------------------
 * Janelas anti-ressalto das ISRs, em microssegundos: o Kconfig as define em
 * ms, e `esp_timer_get_time` devolve us. O tipo `int64_t` evita estouro na
 * multiplicação e coincide com o tipo do relógio.
 * ------------------------------------------------------------------------- */
#define SENS_FREIO_JANELA_US    ((int64_t)CONFIG_BIKE_FREIO_DEBOUNCE_MS * 1000)
#define SENS_BOTAO_JANELA_US    ((int64_t)CONFIG_BIKE_BOTAO_DEBOUNCE_MS * 1000)
#define SENS_HALL_JANELA_US     ((int64_t)CONFIG_BIKE_HALL_DEBOUNCE_MS * 1000)
