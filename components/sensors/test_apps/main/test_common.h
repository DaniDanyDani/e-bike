/*
 * ============================================================================
 *  test_common.h  -  Macros e declarações compartilhadas entre test_sensors.c
 *                    e test_sensors_irq.c
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Reúne as asserções auxiliares para `esp_err_t` e a declaração da função
 *    de desmontagem dos testes de interrupção, usada pela fixture global
 *    (`tearDown` em test_sensors.c).
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhum; apenas macros e uma declaração.
 *
 *  RECURSOS COMPARTILHADOS
 *    Nenhum.
 * ============================================================================
 */
#pragma once

#include "esp_err.h"
#include "unity.h"

/* ---------------------------------------------------------------------------
 * Asserções auxiliares para `esp_err_t`.
 * Justificativa: a mensagem de falha exibe o nome do erro
 * (`esp_err_to_name`), e não apenas o número. A expressão é avaliada uma
 * única vez e guardada em variável local: uma macro que usasse o parâmetro
 * duas vezes executaria duas vezes a chamada sob teste, com efeitos
 * colaterais duplicados.
 * ------------------------------------------------------------------------- */
#define ASSERT_ESP(esperado, expressao)                                        \
    do {                                                                       \
        esp_err_t err_assert_ = (expressao);                                   \
        TEST_ASSERT_EQUAL_MESSAGE((esperado), err_assert_,                     \
                                  esp_err_to_name(err_assert_));               \
    } while (0)
#define ASSERT_ESP_OK(expressao)  ASSERT_ESP(ESP_OK, (expressao))

/**
 * @brief Desfaz o que os testes de interrupção criaram: ISRs (`sensors_irq_deinit`) e a fila de teste.
 *
 * Definida em test_sensors_irq.c. Chamada pelo `tearDown` global
 * (test_sensors.c) após cada TEST_CASE, de qualquer grupo; é inofensiva
 * quando nada foi criado.
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueia.
 *
 * @par Recursos compartilhados
 * `s_fila` (test_sensors_irq.c) e o estado de sensors_irq.c.
 */
void irq_teste_encerrar(void);
