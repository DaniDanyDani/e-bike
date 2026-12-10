/*
 * ============================================================================
 *  test_bike_state.c  -  Testes unitários do componente bike_state
 * ============================================================================
 *
 *  OBJETIVO DO GRUPO
 *    Verificar o contrato da API de bike_state.h: ciclo de vida
 *    (init/deinit), validação de argumentos, estado inicial, isolamento entre
 *    setters, saturação do duty, carimbo de tempo, timeout da exclusão mútua
 *    (*mutex*), coerência sob concorrência e validação da temperatura.
 *
 *  TAG
 *    `[bike_state]` (macro `TAG_TESTE`). Testes de lógica: não usam GPIO,
 *    ADC nem interrupções.
 *
 *  PRECONDIÇÕES DE HARDWARE
 *    Nenhuma. Basta a placa ESP32 conectada pela USB; os módulos externos
 *    podem permanecer ligados ou desligados.
 *
 *  ESTRUTURA DO ARQUIVO
 *    1. Fixture        : setUp/tearDown (isolamento entre testes)
 *    2. Ciclo de vida  : init, deinit, uso antes do init
 *    3. Validação de argumentos
 *    4. Estado inicial
 *    5. Um teste por setter + "não altera os outros campos"
 *    6. Valores-limite (saturação do duty)
 *    7. Carimbo de tempo
 *    8. Timeout do mutex (usa o ponto de teste)
 *    9. Concorrência (leitura coerente, sem leituras parciais; contagem sem perdas)
 *   10. Validação da temperatura (NaN, infinito, limites)
 *
 *  O QUE CADA TEST_CASE VERIFICA (29 casos)
 *    2. "init duplo retorna INVALID_STATE e nao quebra o estado"
 *         segunda inicialização é recusada e preserva o estado gravado.
 *       "deinit seguido de init permite reinicializar"
 *         o módulo pode ser reinicializado após deinit.
 *       "deinit sem init retorna INVALID_STATE"
 *         deinit repetido é recusado.
 *       "snapshot antes do init retorna INVALID_STATE"
 *         leitura sem inicialização é recusada.
 *       "setter antes do init retorna INVALID_STATE"
 *         escrita sem inicialização é recusada.
 *    3. "snapshot com ponteiro NULL retorna INVALID_ARG"
 *         destino NULL é rejeitado.
 *    4. "estado inicial tem todos os campos zerados"
 *         após init, todos os campos valem zero/false.
 *    5. "set_velocidade grava velocidade e pulsos"
 *       "set_freio grava freio e carregador juntos"
 *       "set_freio aceita combinacoes independentes"
 *         o módulo não impõe a regra freio/carregador.
 *       "set_assistencia_solicitada grava o pedido do botao"
 *       "set_assistencia grava ativa e duty"
 *       "set_inclinada grava o estado de inclinacao"
 *       "set_temperatura grava a temperatura"
 *       "set_incrementa_frenagens grava duas frenagens"
 *       "um setter nao altera campos que nao sao dele"
 *         escrever o freio preserva velocidade, pulsos, temperatura e inclinação.
 *    6. "duty 0 e preservado", "duty 100 e preservado (limite exato)",
 *       "duty 101 satura em 100 (primeiro valor invalido)",
 *       "duty 255 satura em 100 (maximo do uint8)"
 *         saturação do duty abaixo, no e acima do limite de 100 %.
 *    7. "escrita carimba o tempo e ele avanca entre escritas"
 *         `atualizado_em_ms` aumenta entre duas escritas separadas por 20 ms.
 *    8. "mutex ocupado gera ESP_ERR_TIMEOUT dentro do prazo"
 *         com o mutex retido, a escrita retorna ESP_ERR_TIMEOUT em
 *         `BIKE_STATE_TIMEOUT_MS` (tolerância de -1 *tick* e +50 ms).
 *       "depois de um timeout o modulo volta a funcionar"
 *         o módulo se recupera após um timeout.
 *    9. "leitura concorrente nunca enxerga freio e carregador discordando"
 *         o snapshot nunca observa freio e carregador em estados distintos
 *         enquanto outra task os grava sempre iguais.
 *       "incrementar_frenagens nao perde contagens entre duas tasks"
 *         2 x 2000 incrementos concorrentes resultam em exatamente 4000.
 *   10. "set_temperatura rejeita NaN e nao altera o estado"
 *       "set_temperatura rejeita infinito"
 *       "set_temperatura rejeita abaixo do zero absoluto"
 *       "set_temperatura aceita o limite minimo exato"
 * ============================================================================
 */

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "unity.h"

#include "bike_state.h"
#include "bike_state_private.h"

#define TAG_TESTE "[bike_state]"   /* tag usada no menu para rodar o grupo todo */

/* ---------------------------------------------------------------------------
 * Constantes do teste
 * ------------------------------------------------------------------------- */

/* Tolerância do timeout: o mutex usa timeout em *ticks* (1 tick = 10 ms com o
 * FreeRTOS a 100 Hz). Para um pedido de 20 ms, a espera real fica entre cerca
 * de 1 tick a menos (a espera começa no meio de um tick) e alguns ticks a
 * mais (latência do escalonador). */
#define TOLERANCIA_ABAIXO_MS   (portTICK_PERIOD_MS)
#define TOLERANCIA_ACIMA_MS    50

/* Teste de concorrência */
#define ITERACOES_CONCORRENCIA   2000   /* suficiente para muitas disputas, termina em ms */
#define STACK_ESCRITOR_BYTES     3072   /* mesma ordem de grandeza das tasks reais */
#define PRIO_ESCRITOR            5      /* >= prioridade do unity (main=1): força disputa real */
#define ESPERA_ESCRITOR_MS       2000   /* teto para o escritor terminar; se estourar = bug */

/* Pausa entre duas escritas para demonstrar que o carimbo de tempo avança.
 * Dois ticks garantem diferença visível em ms mesmo com a granularidade do tick. */
#define PAUSA_TIMESTAMP_MS     (2 * portTICK_PERIOD_MS)

/* ---------------------------------------------------------------------------
 * Asserções auxiliares para esp_err_t.
 * Justificativa: `TEST_ASSERT_EQUAL` isolado reportaria apenas o número
 * ("Expected 0 Was 259"); com o nome do erro ("ESP_ERR_TIMEOUT") o
 * diagnóstico fica legível. A expressão é avaliada uma única vez.
 * ------------------------------------------------------------------------- */
#define ASSERT_ESP(esperado, expressao)                                        \
    do {                                                                       \
        esp_err_t err_assert_ = (expressao);   /* avaliada UMA vez */          \
        TEST_ASSERT_EQUAL_MESSAGE((esperado), err_assert_,                     \
            esp_err_to_name(err_assert_));                                     \
    } while (0)
#define ASSERT_ESP_OK(expressao)  ASSERT_ESP(ESP_OK, (expressao))

/* ============================================================================
 *  1. FIXTURE - garante ISOLAMENTO
 * ============================================================================
 * O Unity chama setUp() antes e tearDown() depois de cada teste.
 * Ordem de montagem (setUp): (1) deinit defensivo; (2) init.
 * Ordem de desmontagem (tearDown): (1) deinit; (2) restauração do nível de
 * log do módulo para ESP_LOG_INFO.
 * Consequência: todo teste começa com o bike_state recém-inicializado e
 * zerado, independentemente do que o teste anterior fez (inclusive se falhou
 * no meio). Se os testes compartilhassem estado, a falha de um teste poderia
 * provocar falhas em cascata em testes corretos, dificultando o diagnóstico.
 * ========================================================================== */

/**
 * @brief Prepara cada teste: desfaz qualquer inicialização residual e inicializa o bike_state.
 *
 * @par Contexto de execução
 * Task do Unity, antes de cada TEST_CASE. Não bloqueia.
 *
 * @par Recursos compartilhados
 * `s_mutex` e `s_estado` (bike_state.c), via `bike_state_deinit` e `bike_state_init`.
 *
 * @par Efeitos colaterais
 * Aborta o teste (`ESP_ERROR_CHECK`) se a inicialização falhar.
 *
 * @par Chamada por
 * Unity, antes de cada TEST_CASE deste arquivo.
 */
void setUp(void) {
    /* Garante ponto de partida limpo mesmo se um teste anterior deixou o
     * módulo inicializado. O retorno é ignorado deliberadamente:
     * ESP_ERR_INVALID_STATE aqui significa apenas "já estava limpo". */
    (void)bike_state_deinit();
    ESP_ERROR_CHECK(bike_state_init());
}

/**
 * @brief Encerra cada teste: desfaz a inicialização e restaura o nível de log do módulo.
 *
 * @par Contexto de execução
 * Task do Unity, após cada TEST_CASE (inclusive em falha). Não bloqueia.
 *
 * @par Recursos compartilhados
 * `s_mutex` (bike_state.c), via `bike_state_deinit`; nível de log global da TAG "bike_state".
 *
 * @par Chamada por
 * Unity, após cada TEST_CASE deste arquivo.
 */
void tearDown(void) {
    (void)bike_state_deinit();   /* idem: pode já ter sido desfeito pelo teste */
    esp_log_level_set("bike_state", ESP_LOG_INFO);  /* restaura se um teste silenciou */
}

/**
 * @brief Suprime o log do módulo bike_state durante o teste corrente.
 *
 * Alguns testes provocam erros deliberadamente e o módulo registra
 * `ESP_LOGE`/`ESP_LOGW`; a supressão evita que o relatório pareça indicar
 * falha real. O nível é restaurado em `tearDown`.
 *
 * @par Contexto de execução
 * Task do Unity. Não bloqueia.
 *
 * @par Recursos compartilhados
 * Nível de log da TAG "bike_state" (configuração global do `esp_log`).
 *
 * @par Chamada por
 * test_bike_state.c: TEST_CASE que provocam erros de ciclo de vida ou de timeout.
 */
static void silenciar_log_bike_state(void) {
    esp_log_level_set("bike_state", ESP_LOG_NONE);
}

/* ============================================================================
 *  2. CICLO DE VIDA
 * ========================================================================== */

TEST_CASE("init duplo retorna INVALID_STATE e nao quebra o estado", TAG_TESTE) {
    /* ARRANGE: setUp já chamou init uma vez; grava-se um valor reconhecível. */
    silenciar_log_bike_state();
    ASSERT_ESP_OK(bike_state_set_temperatura(25.0f));

    /* ACT */
    esp_err_t err = bike_state_init();

    /* ASSERT: a chamada foi recusada e o estado anterior foi preservado
     * (init duplo não zera o estado). */
    ASSERT_ESP(ESP_ERR_INVALID_STATE, err);
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 25.0f, s.temperatura_c);
}

TEST_CASE("deinit seguido de init permite reinicializar", TAG_TESTE) {
    /* ARRANGE + ACT */
    ASSERT_ESP_OK(bike_state_deinit());
    esp_err_t err = bike_state_init();

    /* ASSERT */
    ASSERT_ESP_OK(err);
}

TEST_CASE("deinit sem init retorna INVALID_STATE", TAG_TESTE) {
    /* ARRANGE: desfaz o init do setUp */
    silenciar_log_bike_state();
    ASSERT_ESP_OK(bike_state_deinit());

    /* ACT + ASSERT: segundo deinit consecutivo */
    ASSERT_ESP(ESP_ERR_INVALID_STATE, bike_state_deinit());
}

TEST_CASE("snapshot antes do init retorna INVALID_STATE", TAG_TESTE) {
    /* ARRANGE */
    silenciar_log_bike_state();
    ASSERT_ESP_OK(bike_state_deinit());
    estado_bicicleta_t s;

    /* ACT + ASSERT */
    ASSERT_ESP(ESP_ERR_INVALID_STATE, bike_state_snapshot(&s));
}

TEST_CASE("setter antes do init retorna INVALID_STATE", TAG_TESTE) {
    /* Demonstra que a ausência de inicialização é detectada em qualquer
     * entrada da API, e não apenas no snapshot. */
    silenciar_log_bike_state();
    ASSERT_ESP_OK(bike_state_deinit());

    ASSERT_ESP(ESP_ERR_INVALID_STATE, bike_state_set_inclinada(true));
}

/* ============================================================================
 *  3. VALIDAÇÃO DE ARGUMENTOS
 * ========================================================================== */

TEST_CASE("snapshot com ponteiro NULL retorna INVALID_ARG", TAG_TESTE) {
    ASSERT_ESP(ESP_ERR_INVALID_ARG, bike_state_snapshot(NULL));
}

/* ============================================================================
 *  4. ESTADO INICIAL
 * ========================================================================== */

TEST_CASE("estado inicial tem todos os campos zerados", TAG_TESTE) {
    /* ARRANGE: setUp acabou de inicializar. */
    estado_bicicleta_t s;

    /* ACT */
    ASSERT_ESP_OK(bike_state_snapshot(&s));

    /* ASSERT: um campo por linha. Em caso de falha, a linha reportada pelo
     * Unity identifica exatamente o campo com valor indevido. */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, s.velocidade_kmh);
    TEST_ASSERT_EQUAL_UINT32(0, s.pulsos_total);
    TEST_ASSERT_FALSE(s.freio_acionado);
    TEST_ASSERT_FALSE(s.carregador_ligado);
    TEST_ASSERT_FALSE(s.assistencia_solicitada);
    TEST_ASSERT_FALSE(s.assistencia_ativa);
    TEST_ASSERT_FALSE(s.inclinada);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, s.temperatura_c);
    TEST_ASSERT_EQUAL_UINT8(0, s.motor_duty_pct);
    TEST_ASSERT_EQUAL_UINT32(0, s.atualizado_em_ms);
}

/* ============================================================================
 *  5. UM TESTE POR SETTER
 * ========================================================================== */

TEST_CASE("set_velocidade grava velocidade e pulsos", TAG_TESTE) {
    /* ARRANGE: valores distintos e reconhecíveis. Os valores 0 e 1 são
     * evitados porque coincidem com o valor inicial e ocultariam a falha
     * de uma escrita não realizada. */
    const float     vel_esperada     = 17.5f;
    const uint32_t  pulsos_esperados = 1234;

    /* ACT */
    ASSERT_ESP_OK(bike_state_set_velocidade(vel_esperada, pulsos_esperados));

    /* ASSERT */
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, vel_esperada, s.velocidade_kmh);
    TEST_ASSERT_EQUAL_UINT32(pulsos_esperados, s.pulsos_total);
}

TEST_CASE("set_freio grava freio e carregador juntos", TAG_TESTE) {
    ASSERT_ESP_OK(bike_state_set_freio(true, true));

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.freio_acionado);
    TEST_ASSERT_TRUE(s.carregador_ligado);
}

TEST_CASE("set_freio aceita combinacoes independentes", TAG_TESTE) {
    /* O módulo não impõe a regra "carregador só liga com freio": essa regra
     * pertence à Task Freio. O bike_state apenas armazena dados; este teste
     * documenta essa fronteira de responsabilidade. */
    ASSERT_ESP_OK(bike_state_set_freio(false, true));

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FALSE(s.freio_acionado);
    TEST_ASSERT_TRUE(s.carregador_ligado);
}

TEST_CASE("set_assistencia_solicitada grava o pedido do botao", TAG_TESTE) {
    ASSERT_ESP_OK(bike_state_set_assistencia_solicitada(true));

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.assistencia_solicitada);
}

TEST_CASE("set_assistencia grava ativa e duty", TAG_TESTE) {
    ASSERT_ESP_OK(bike_state_set_assistencia(true, 60));

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.assistencia_ativa);
    TEST_ASSERT_EQUAL_UINT8(60, s.motor_duty_pct);
}

TEST_CASE("set_inclinada grava o estado de inclinacao", TAG_TESTE) {
    ASSERT_ESP_OK(bike_state_set_inclinada(true));

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.inclinada);
}

TEST_CASE("set_temperatura grava a temperatura", TAG_TESTE) {
    ASSERT_ESP_OK(bike_state_set_temperatura(36.6f));

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 36.6f, s.temperatura_c);
}

TEST_CASE("set_incrementa_frenagens grava duas frenagens", TAG_TESTE) {
    ASSERT_ESP_OK(bike_state_incrementar_frenagens());
    ASSERT_ESP_OK(bike_state_incrementar_frenagens());

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_EQUAL_UINT32(2, s.contador_frenagens);
}

TEST_CASE("um setter nao altera campos que nao sao dele", TAG_TESTE) {
    /* Teste de não regressão de efeito colateral: detecta o defeito típico de
     * um setter duplicado que grava no campo errado. */
    /* ARRANGE: três campos com valores conhecidos */
    ASSERT_ESP_OK(bike_state_set_velocidade(10.0f, 500));
    ASSERT_ESP_OK(bike_state_set_temperatura(30.0f));
    ASSERT_ESP_OK(bike_state_set_inclinada(true));

    /* ACT: escreve somente o freio */
    ASSERT_ESP_OK(bike_state_set_freio(true, true));

    /* ASSERT: os demais campos permanecem inalterados */
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f, s.velocidade_kmh);
    TEST_ASSERT_EQUAL_UINT32(500, s.pulsos_total);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 30.0f, s.temperatura_c);
    TEST_ASSERT_TRUE(s.inclinada);
}

/* ============================================================================
 *  6. VALORES-LIMITE: saturação do duty em 100 %
 *  Defeitos concentram-se nas fronteiras: testa-se abaixo, no e acima do limite.
 * ========================================================================== */

TEST_CASE("duty 0 e preservado", TAG_TESTE) {
    ASSERT_ESP_OK(bike_state_set_assistencia(false, 0));
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_EQUAL_UINT8(0, s.motor_duty_pct);
}

TEST_CASE("duty 100 e preservado (limite exato)", TAG_TESTE) {
    ASSERT_ESP_OK(bike_state_set_assistencia(true, 100));
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_EQUAL_UINT8(100, s.motor_duty_pct);
}

TEST_CASE("duty 101 satura em 100 (primeiro valor invalido)", TAG_TESTE) {
    ASSERT_ESP_OK(bike_state_set_assistencia(true, 101));
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_EQUAL_UINT8(100, s.motor_duty_pct);
}

TEST_CASE("duty 255 satura em 100 (maximo do uint8)", TAG_TESTE) {
    ASSERT_ESP_OK(bike_state_set_assistencia(true, UINT8_MAX));
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_EQUAL_UINT8(100, s.motor_duty_pct);
}

/* ============================================================================
 *  7. CARIMBO DE TEMPO
 * ========================================================================== */

TEST_CASE("escrita carimba o tempo e ele avanca entre escritas", TAG_TESTE) {
    /* ARRANGE: primeira escrita */
    ASSERT_ESP_OK(bike_state_set_inclinada(true));
    estado_bicicleta_t antes;
    ASSERT_ESP_OK(bike_state_snapshot(&antes));

    /* ACT: aguarda um intervalo conhecido e escreve novamente.
     * vTaskDelay bloqueia a task (sem espera ativa) e é o meio adequado de
     * deixar o tempo transcorrer em um teste. */
    vTaskDelay(pdMS_TO_TICKS(PAUSA_TIMESTAMP_MS));
    ASSERT_ESP_OK(bike_state_set_inclinada(false));
    estado_bicicleta_t depois;
    ASSERT_ESP_OK(bike_state_snapshot(&depois));

    /* ASSERT: o relógio avançou. Compara-se "maior que", e não um valor
     * exato: o tempo real não é exato, e um teste que exige exatidão torna-se
     * instável. */
    TEST_ASSERT_GREATER_THAN_UINT32(antes.atualizado_em_ms, depois.atualizado_em_ms);
}

/* ============================================================================
 *  8. TIMEOUT DO MUTEX  (usa o ponto de teste bike_state_test_get_mutex)
 * ========================================================================== */

TEST_CASE("mutex ocupado gera ESP_ERR_TIMEOUT dentro do prazo", TAG_TESTE) {
    /* ARRANGE: o teste toma o mutex e o retém. O mutex padrão não é
     * recursivo: se a mesma task tentar tomá-lo novamente, bloqueia até o
     * timeout. Isso reproduz a situação de outra task travada retendo o
     * mutex, sem necessidade de criar outra task. */
    silenciar_log_bike_state();   /* o módulo loga ESP_LOGE de propósito aqui */
    SemaphoreHandle_t mutex = bike_state_test_get_mutex();
    TEST_ASSERT_NOT_NULL(mutex);
    TEST_ASSERT_EQUAL(pdTRUE, xSemaphoreTake(mutex, 0));

    /* ACT: mede o tempo até a chamada desistir */
    int64_t t0 = esp_timer_get_time();
    esp_err_t err = bike_state_set_inclinada(true);
    int32_t decorrido_ms = (int32_t)((esp_timer_get_time() - t0) / 1000);

    /* LIMPEZA ANTES DAS ASSERÇÕES: uma asserção que falha aborta o teste
     * (longjmp) e o código seguinte não é executado. Devolver o mutex após as
     * asserções deixaria o recurso retido. O tearDown também protege, mas a
     * prática adotada é liberar os recursos antes de verificar. */
    xSemaphoreGive(mutex);

    /* ASSERT 1: retornou o erro correto */
    ASSERT_ESP(ESP_ERR_TIMEOUT, err);
    /* ASSERT 2: esperou aproximadamente BIKE_STATE_TIMEOUT_MS (não retornou
     * imediatamente nem aguardou indefinidamente). */
    TEST_ASSERT_GREATER_OR_EQUAL_INT32(BIKE_STATE_TIMEOUT_MS - TOLERANCIA_ABAIXO_MS, decorrido_ms);
    TEST_ASSERT_LESS_OR_EQUAL_INT32(BIKE_STATE_TIMEOUT_MS + TOLERANCIA_ACIMA_MS, decorrido_ms);
}

TEST_CASE("depois de um timeout o modulo volta a funcionar", TAG_TESTE) {
    /* Verifica a recuperação: um timeout não pode deixar o módulo inoperante. */
    silenciar_log_bike_state();
    SemaphoreHandle_t mutex = bike_state_test_get_mutex();
    TEST_ASSERT_EQUAL(pdTRUE, xSemaphoreTake(mutex, 0));
    ASSERT_ESP(ESP_ERR_TIMEOUT, bike_state_set_inclinada(true));
    xSemaphoreGive(mutex);

    /* ACT + ASSERT: com o mutex liberado, a escrita volta a funcionar */
    ASSERT_ESP_OK(bike_state_set_inclinada(true));
    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_TRUE(s.inclinada);
}

/* ============================================================================
 *  9. CONCORRÊNCIA: leitura coerente (sem leituras parciais)
 * ========================================================================== */

/* Contexto compartilhado entre o teste e a task auxiliar (escritora ou
 * incrementadora), alocado na pilha do TEST_CASE.
 *   `terminou`: semáforo binário; a task auxiliar executa "give" ao terminar
 *               e o teste executa "take" com teto de ESPERA_ESCRITOR_MS.
 *   `erros`   : escrito apenas pela task auxiliar; lido pelo teste somente
 *               após obter `terminou` (o par give/take estabelece a ordenação
 *               de memória necessária), portanto sem condição de corrida.
 */
typedef struct {
    SemaphoreHandle_t terminou;   /* escritor dá "give" ao acabar */
    uint32_t          erros;      /* quantas escritas retornaram erro */
} contexto_escritor_t;

/**
 * @brief Task auxiliar que alterna (freio=1, carregador=1) e (freio=0, carregador=0) ITERACOES_CONCORRENCIA vezes.
 *
 * Os dois campos são sempre gravados com valores iguais; qualquer leitura
 * que os observe diferentes indica leitura parcial.
 *
 * @param arg Ponteiro para `contexto_escritor_t`, alocado na pilha do TEST_CASE que cria a task.
 *
 * @par Contexto de execução
 * Task "escritora_teste", prioridade PRIO_ESCRITOR (5), sem afinidade de
 * núcleo. Bloqueia apenas dentro de `bike_state_set_freio`. Encerra-se com
 * `vTaskDelete(NULL)`.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (bike_state.c), via `bike_state_set_freio`; disputado com
 *   `bike_state_snapshot` chamada pela task do Unity.
 * - `ctx->erros`: escrito aqui; lido pelo teste após `ctx->terminou`.
 * - `ctx->terminou`: "give" ao final.
 *
 * @par Chamada por
 * TEST_CASE "leitura concorrente nunca enxerga freio e carregador discordando"
 * (criada com `xTaskCreatePinnedToCore`).
 */
static void task_escritora(void *arg) {
    contexto_escritor_t *ctx = (contexto_escritor_t *)arg;
    bool valor = false;

    for (uint32_t i = 0; i < ITERACOES_CONCORRENCIA; i++) {
        valor = !valor;
        if (bike_state_set_freio(valor, valor) != ESP_OK) {
            ctx->erros++;
        }
    }
    xSemaphoreGive(ctx->terminou);
    /* vTaskDelete(NULL): a task remove a si mesma. Uma task do FreeRTOS não
     * pode retornar de sua função: o retorno sem exclusão provoca abort. */
    vTaskDelete(NULL);
}

TEST_CASE("leitura concorrente nunca enxerga freio e carregador discordando", TAG_TESTE) {
    /* ARRANGE */
    contexto_escritor_t ctx = { .terminou = xSemaphoreCreateBinary(), .erros = 0 };
    TEST_ASSERT_NOT_NULL(ctx.terminou);
    uint32_t leituras_incoerentes = 0;
    uint32_t leituras_com_erro    = 0;

    /* tskNO_AFFINITY: o escalonador escolhe o núcleo. No ESP32 de dois
     * núcleos a task pode executar em paralelo real com o teste, o que
     * aumenta a probabilidade de disputa. */
    BaseType_t ok = xTaskCreatePinnedToCore(task_escritora, "escritora_teste",
        STACK_ESCRITOR_BYTES, &ctx,
        PRIO_ESCRITOR, NULL, tskNO_AFFINITY);
    TEST_ASSERT_EQUAL(pdPASS, ok);

    /* ACT: lê o estado enquanto o escritor escreve */
    for (uint32_t i = 0; i < ITERACOES_CONCORRENCIA; i++) {
        estado_bicicleta_t s;
        if (bike_state_snapshot(&s) != ESP_OK) {
            leituras_com_erro++;
        } else if (s.freio_acionado != s.carregador_ligado) {
            leituras_incoerentes++;   /* o escritor SEMPRE grava os dois iguais */
        }
    }

    /* Aguarda o término do escritor (bloqueando, sem espera ativa) com um
     * teto. Se o teto for excedido, o escritor travou, o que por si só
     * constitui falha do teste. */
    BaseType_t terminou = xSemaphoreTake(ctx.terminou, pdMS_TO_TICKS(ESPERA_ESCRITOR_MS));
    /* Concede tempo à task IDLE para liberar a task já excluída (TCB e pilha)
     * antes da destruição do semáforo; evita condição de corrida na
     * destruição de recursos. */
    vTaskDelay(pdMS_TO_TICKS(portTICK_PERIOD_MS * 2));
    vSemaphoreDelete(ctx.terminou);

    /* ASSERT: as ocorrências são contadas no laço e verificadas apenas ao
     * final (uma asserção dentro do laço abortaria o teste com o escritor
     * ainda em execução). */
    TEST_ASSERT_EQUAL_MESSAGE(pdTRUE, terminou, "escritor nao terminou no prazo");
    TEST_ASSERT_EQUAL_UINT32(0, ctx.erros);
    TEST_ASSERT_EQUAL_UINT32(0, leituras_com_erro);
    TEST_ASSERT_EQUAL_UINT32(0, leituras_incoerentes);
}

/**
 * @brief Task auxiliar que chama `bike_state_incrementar_frenagens` ITERACOES_CONCORRENCIA vezes.
 *
 * @param arg Ponteiro para `contexto_escritor_t`, alocado na pilha do TEST_CASE que cria a task.
 *
 * @par Contexto de execução
 * Task "incrementadora_teste", prioridade PRIO_ESCRITOR (5), sem afinidade de
 * núcleo. Bloqueia apenas dentro de `bike_state_incrementar_frenagens`.
 * Encerra-se com `vTaskDelete(NULL)`.
 *
 * @par Recursos compartilhados
 * - `s_mutex` (bike_state.c), via `bike_state_incrementar_frenagens`;
 *   disputado com a task do Unity, que executa os mesmos incrementos.
 * - `ctx->erros`: escrito aqui; lido pelo teste após `ctx->terminou`.
 * - `ctx->terminou`: "give" ao final.
 *
 * @par Chamada por
 * TEST_CASE "incrementar_frenagens nao perde contagens entre duas tasks"
 * (criada com `xTaskCreatePinnedToCore`).
 */
static void task_incrementadora(void *arg) {
    contexto_escritor_t *ctx = (contexto_escritor_t *)arg;

    for (uint32_t i = 0; i < ITERACOES_CONCORRENCIA; i++) {
        if (bike_state_incrementar_frenagens() != ESP_OK) {
            ctx->erros++;
        }
    }
    xSemaphoreGive(ctx->terminou);
    vTaskDelete(NULL);
}

TEST_CASE("incrementar_frenagens nao perde contagens entre duas tasks", TAG_TESTE) {
    /* ARRANGE */
    contexto_escritor_t ctx = { .terminou = xSemaphoreCreateBinary(), .erros = 0 };
    TEST_ASSERT_NOT_NULL(ctx.terminou);
    uint32_t erros_do_teste = 0;

    BaseType_t ok = xTaskCreatePinnedToCore(task_incrementadora, "incrementadora_teste",
        STACK_ESCRITOR_BYTES, &ctx,
        PRIO_ESCRITOR, NULL, tskNO_AFFINITY);
    TEST_ASSERT_EQUAL(pdPASS, ok);

    /* ACT: a task do teste também incrementa, em disputa com a auxiliar */
    for (uint32_t i = 0; i < ITERACOES_CONCORRENCIA; i++) {
        if (bike_state_incrementar_frenagens() != ESP_OK) {
            erros_do_teste++;
        }
    }
    BaseType_t terminou = xSemaphoreTake(ctx.terminou, pdMS_TO_TICKS(ESPERA_ESCRITOR_MS));
    vTaskDelay(pdMS_TO_TICKS(portTICK_PERIOD_MS * 2));  /* IDLE limpa a task deletada */
    vSemaphoreDelete(ctx.terminou);

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));

    /* ASSERT: todo incremento é contabilizado; 2 tasks x N = 2N, sem perdas */
    TEST_ASSERT_EQUAL_MESSAGE(pdTRUE, terminou, "incrementadora nao terminou no prazo");
    TEST_ASSERT_EQUAL_UINT32(0, ctx.erros);
    TEST_ASSERT_EQUAL_UINT32(0, erros_do_teste);
    TEST_ASSERT_EQUAL_UINT32(2U * ITERACOES_CONCORRENCIA, s.contador_frenagens);
}

/* ============================================================================
 *  10. VALIDAÇÃO DA TEMPERATURA: NaN, infinito e limites de plausibilidade
 * ========================================================================== */

TEST_CASE("set_temperatura rejeita NaN e nao altera o estado", TAG_TESTE) {
    /* ARRANGE: valor conhecido, para demonstrar que não foi sobrescrito */
    ASSERT_ESP_OK(bike_state_set_temperatura(30.0f));

    /* ACT + ASSERT */
    ASSERT_ESP(ESP_ERR_INVALID_ARG, bike_state_set_temperatura(NAN));

    estado_bicicleta_t s;
    ASSERT_ESP_OK(bike_state_snapshot(&s));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 30.0f, s.temperatura_c);
}

TEST_CASE("set_temperatura rejeita infinito", TAG_TESTE) {
    ASSERT_ESP(ESP_ERR_INVALID_ARG, bike_state_set_temperatura(INFINITY));
}

TEST_CASE("set_temperatura rejeita abaixo do zero absoluto", TAG_TESTE) {
    ASSERT_ESP(ESP_ERR_INVALID_ARG, bike_state_set_temperatura(-300.0f));
}

TEST_CASE("set_temperatura aceita o limite minimo exato", TAG_TESTE) {
    ASSERT_ESP_OK(bike_state_set_temperatura(TEMPERATURA_MIN_C));
}