/*
 * ============================================================================
 *  sensors.h  -  API pública dos sensores lidos por POLLING (KY-020 e NTC)
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *  --------------------
 *  Camada de "sentidos" do sistema. Converte sinais elétricos em dados do
 *  projeto (inclinada? / temperatura em °C). Os sensores por INTERRUPÇÃO
 *  (freio, Hall, botão) entram em outro módulo.
 *
 *  QUEM CHAMA O QUÊ
 *  ----------------
 *   - Inclinação: Task Inclinação (200 ms), que usa o debounce abaixo e grava
 *     o resultado no bike_state.
 *   - Temperatura: uma task periódica (decidiremos na integração).
 *  REGRA: um ÚNICO leitor por sensor. O handle de calibração do ADC não é
 *  thread-safe e o debounce guarda estado na struct do chamador.
 *
 *  NÃO CHAME DE ISR: adc_oneshot_read usa mutex.
 *
 *  SIMBÓLICO x HARDWARE REAL
 *  -------------------------
 *   - KY-020: chave de esfera. Numa bicicleta real usaríamos um acelerômetro/
 *     IMU (ex.: MPU6050 por I2C), que informa o ângulo, não só "inclinou".
 *   - NTC: no real, o sensor ficaria no motor/bateria, com cabo blindado e
 *     filtro; o resistor fixo seria de precisão (1 %).
 * ============================================================================
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Polaridades vindas do menuconfig */
#ifdef CONFIG_BIKE_NTC_NO_LADO_ALTO
#define SENSORS_NTC_NO_LADO_ALTO         true
#else
#define SENSORS_NTC_NO_LADO_ALTO         false
#endif

#ifdef CONFIG_BIKE_INCLINACAO_ATIVO_ALTO
#define SENSORS_INCLINACAO_ATIVO_ALTO    true
#else
#define SENSORS_INCLINACAO_ATIVO_ALTO    false
#endif

/* Faixa de temperatura considerada PLAUSÍVEL. Fora dela a leitura é tratada
 * como falha de sensor. Origem: -40 °C e 125 °C são os limites usuais de NTC
 * 10 kΩ encapsulado em epóxi. */
#define SENSORS_TEMP_MIN_C   (-40.0f)
#define SENSORS_TEMP_MAX_C   (125.0f)

/* LM35: saída linear de 10 mV por grau Celsius (datasheet). */
#define SENSORS_LM35_MV_POR_GRAU   10.0f

/** mV -> °C do LM35 (T = mV / 10) mais o offset de calibração.
 *  NaN se mv for NaN, infinito ou negativo. Função PURA. */
float sensors_lm35_mv_para_celsius(float mv, float offset_c);

/* --------------------------- lógica PURA ---------------------------------- */

/** Parâmetros do divisor + NTC (vêm do Kconfig; testes usam valores próprios). */
typedef struct {
    float vcc_mv;            /* tensão de alimentação do divisor              */
    float r_fixo_ohms;       /* resistor fixo do divisor                      */
    float r0_ohms;           /* resistência do NTC em t0_c                    */
    float t0_c;              /* temperatura de referência do NTC (25 °C)      */
    float beta;              /* constante Beta (K)                            */
    bool  ntc_no_lado_alto;  /* true: VCC -> NTC -> saída -> R fixo -> GND    */
    float offset_c;          /* correção de calibração, em °C                 */
} sensors_ntc_params_t;

/** Parâmetros preenchidos a partir do menuconfig. */
sensors_ntc_params_t sensors_ntc_params_padrao(void);

/** Resistência do NTC (Ω) a partir da tensão de saída do divisor (mV).
 *  Devolve NAN se mv <= 0, mv >= vcc ou p == NULL (divisor em curto/aberto). */
float sensors_ntc_resistencia_ohms(float mv, const sensors_ntc_params_t *p);

/** Temperatura (°C) pelo modelo Beta a partir da resistência do NTC.
 *  NÃO aplica offset. NAN se entrada inválida. */
float sensors_ntc_resistencia_para_celsius(float r_ntc_ohms, const sensors_ntc_params_t *p);

/** mV -> °C completo (resistência + Beta + offset). NAN se inválido. */
float sensors_ntc_mv_para_celsius(float mv, const sensors_ntc_params_t *p);

/** Converte nível do pino (0/1) em "ativo?" dada a polaridade. */
bool sensors_nivel_para_ativo(int nivel, bool ativo_alto);

/** Estado do filtro anti-bounce. O DONO é a task chamadora (sem globais). */
typedef struct {
    bool    estavel;     /* último valor confirmado                        */
    bool    candidato;   /* valor divergente em observação                 */
    uint8_t contagem;    /* leituras consecutivas do candidato             */
} sensors_debounce_t;

void sensors_debounce_init(sensors_debounce_t *d, bool inicial);

/** Alimenta uma leitura bruta; devolve o valor ESTÁVEL. A mudança só é
 *  aceita após `necessarias` leituras iguais e consecutivas
 *  (0 ou 1 = sem filtro). */
bool sensors_debounce_passo(sensors_debounce_t *d, bool leitura_bruta, uint8_t necessarias);

/* ------------------------------- driver ----------------------------------- */

/** Configura o GPIO da inclinação e o ADC1 + calibração do NTC. */
esp_err_t sensors_init(void);
/** Libera o ADC e o pino (simétrico ao init). */
esp_err_t sensors_deinit(void);

/** Leitura BRUTA da inclinação (sem debounce). */
esp_err_t sensors_inclinacao_ler_bruto(bool *inclinado);

/** Tensão na saída do divisor, em mV calibrados (média de várias amostras).
 *  Útil para calibrar na bancada. */
esp_err_t sensors_ntc_ler_mv(float *mv);

/** Temperatura em °C.
 *  @return ESP_ERR_INVALID_RESPONSE se a tensão estiver fora da faixa válida
 *          (sensor desconectado, em curto ou ADC saturado) ou se o resultado
 *          sair de SENSORS_TEMP_MIN_C..MAX_C. */
esp_err_t sensors_temperatura_ler(float *celsius);

/** Tensão na saída do divisor dentro da janela confiável do ADC?
 *  NaN é inválido. Função pura. */
bool sensors_adc_mv_valido(float mv);

#ifdef __cplusplus
}
#endif