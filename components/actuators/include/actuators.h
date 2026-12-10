/*
 * ============================================================================
 *  actuators.h  -  API pública dos atuadores da bicicleta
 * ============================================================================
 *  transforma decisões (ligar carregador,
 *  motor a X %) em sinais elétricos.
 *
 *   - Carregador (relé)  -> só a Task Freio
 *   - Motor (PWM)        -> só a Task Assistência
 *   - Alerta             -> várias tasks (liga/desliga simples, sem estado)
 *  Com um único escritor por atuador não é preciso mutex por atuador.
 *  Se duas tasks escrevessem o MESMO atuador, aí sim precisaríamos de mutex.
 *
 *   - Carregador: aqui é um relé 5 V. No real seria um conversor DC-DC
 *     bidirecional (frenagem regenerativa) com proteção de corrente.
 *   - Motor: aqui é um LED com PWM. No real seria um controlador (ESC) de
 *     motor BLDC; o PWM viraria sinal de acelerador, com rampa de aceleração
 *     e limite de corrente.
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

/* Percentual máximo aceito para o motor (100 % = potência plena). */
#define ACTUATORS_PCT_MAX            100U

/* Resolução do PWM: 10 bits => 1024 degraus. Origem: com 5 kHz o clock do
 * LEDC (80 MHz) permite até ~14 bits; 10 bits dá resolução de sobra
 * (~0,1 %) sem exigir clock alto. */
#define ACTUATORS_MOTOR_PWM_BITS     10U
/* Valor máximo do contador do duty. Usamos 2^N - 1 (1023) e não 2^N, porque
 * é o valor que todo chip da família ESP32 aceita sem ambiguidade. */
#define ACTUATORS_MOTOR_DUTY_MAX     ((1U << ACTUATORS_MOTOR_PWM_BITS) - 1U)
/* Polaridade do relé, vinda do menuconfig. */
#ifdef CONFIG_BIKE_RELE_ATIVO_ALTO
#define ACTUATORS_RELE_ATIVO_ALTO    true
#else
#define ACTUATORS_RELE_ATIVO_ALTO    false
#endif

/* ----------------------------- ciclo de vida ----------------------------- */

/**
 * @brief Configura GPIOs e PWM e coloca TUDO em estado seguro
 *        (carregador desligado, motor 0 %, alerta desligado).
 * @return ESP_OK; ESP_ERR_INVALID_STATE se já inicializado; ou o erro do
 *         driver (ex.: ESP_ERR_INVALID_ARG para GPIO inválido).
 */
esp_err_t actuators_init(void);

/** @brief Leva tudo ao estado seguro e marca como não inicializado.
 *  Usado principalmente por testes. ESP_ERR_INVALID_STATE se não inicializado. */
esp_err_t actuators_deinit(void);

/* ------------------------------- atuadores ------------------------------- */

/** @brief Liga/desliga o relé do carregador. */
esp_err_t actuators_carregador_set(bool ligado);

/** @brief Lê o estado REAL do pino do relé (não um valor guardado). */
esp_err_t actuators_carregador_esta_ligado(bool *ligado);

/** @brief Define o duty do motor em % (0..100).
 *  @return ESP_ERR_INVALID_ARG se pct > 100 (o valor anterior é mantido). */
esp_err_t actuators_motor_set_duty_pct(uint8_t pct);

/** @brief Devolve o último duty aplicado, em %. */
esp_err_t actuators_motor_get_duty_pct(uint8_t *pct);

/** @brief Liga/desliga o alerta local (buzzer). */
esp_err_t actuators_alerta_set(bool ligado);

/** @brief Leva TODOS os atuadores ao estado seguro, na ordem
 *  motor -> carregador -> alerta. Tenta todos mesmo se um falhar. */
esp_err_t actuators_desligar_tudo(void);

/* -------------------- lógica PURA (testável sem hardware) ------------------ */

/**
 * @brief Próximo duty (em %) de uma rampa por software, limitado a passo_pct
 *        por chamada. Função PURA: sem hardware e sem estado.
 */
uint8_t actuators_rampa_proximo_passo(uint8_t atual_pct, uint8_t alvo_pct, uint8_t passo_pct);

/** @brief Converte percentual em contagem de duty do LEDC (com arredondamento;
 *  satura em ACTUATORS_PCT_MAX). Função pura: sem GPIO, sem estado. */
uint32_t actuators_pct_para_duty(uint8_t pct);

/** @brief Nível lógico do pino do relé para o estado desejado, dada a
 *  polaridade. Função pura. */
uint32_t actuators_nivel_rele(bool ligado, bool ativo_alto);

#ifdef __cplusplus
}
#endif