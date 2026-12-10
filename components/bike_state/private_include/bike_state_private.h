/*
 * ============================================================================
 *  bike_state_private.h  -  Ponto de teste (*test seam*) do bike_state
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    Expõe o handle da exclusão mútua (*mutex*) interna do bike_state apenas
 *    para o app de teste do componente. A pasta private_include/ é registrada
 *    como PRIV_INCLUDE_DIRS no CMakeLists.txt do componente; outros
 *    componentes não a enxergam. O app de teste a inclui explicitamente
 *    (test_apps/main/CMakeLists.txt).
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Nenhum; apenas declaração.
 *
 *  RECURSOS COMPARTILHADOS
 *    `s_mutex` (bike_state.c): o handle devolvido permite ao teste tomar o
 *    mutex diretamente, simulando uma task que o retém.
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    Uso exclusivo em testes. Não deve ser incluído pelo firmware.
 * ============================================================================
 */
#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

/**
 * @brief Devolve o handle da exclusão mútua interna (NULL se o módulo não estiver inicializado).
 * @warning Exclusivo para testes. Enquanto o mutex estiver retido, todas as
 *          funções do bike_state bloqueiam até `BIKE_STATE_TIMEOUT_MS`; o
 *          handle deve sempre ser devolvido com `xSemaphoreGive`.
 *
 * @par Contexto de execução
 * Task de teste (Unity). Não bloqueia.
 *
 * @par Recursos compartilhados
 * Lê `s_mutex` sem proteção (consulte bike_state.c).
 */
SemaphoreHandle_t bike_state_test_get_mutex(void);