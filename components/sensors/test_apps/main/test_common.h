/* Macros e declarações compartilhadas entre test_sensors.c e test_sensors_irq.c */
#pragma once

#include "esp_err.h"
#include "unity.h"

/* Avalia a expressão UMA vez (lição do bug do contador). */
#define ASSERT_ESP(esperado, expressao)                                        \
    do {                                                                       \
        esp_err_t err_assert_ = (expressao);                                   \
        TEST_ASSERT_EQUAL_MESSAGE((esperado), err_assert_,                     \
                                  esp_err_to_name(err_assert_));               \
    } while (0)
#define ASSERT_ESP_OK(expressao)  ASSERT_ESP(ESP_OK, (expressao))

/* Definida em test_sensors_irq.c: desfaz o que os testes de interrupção
 * criaram (ISRs e fila). Chamada pelo tearDown global. */
void irq_teste_encerrar(void);