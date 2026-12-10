/*
 * ============================================================================
 *  test_task_telemetria.c  -  Testes da Task Telemetria
 * ============================================================================
 *  GRUPOS
 *    [logica]  telemetria_agregar e telemetria_formatar_linha (puras), com
 *              um teste do texto EXATO (golden) do formato.
 *    [hw]      ciclo de vida da task.
 *    [integ]   com a task real. O destino é um ESCRITOR INJETADO que guarda as
 *              linhas numa fila estática (injeção de dependência).
 * ============================================================================
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "unity.h"

#include "bike_state.h"
#include "task_telemetria.h"
#include "tasks_amostras.h"
#include "tasks_config.h"
#include "test_fixture.h"

#define TAG_LOGICA  "[task_telemetria][logica]"
#define TAG_HW      "[task_telemetria][hw]"
#define TAG_INTEG   "[task_telemetria][integ]"

#define ASSERT_ESP(esperado, expressao)                                        \
    do {                                                                       \
        esp_err_t err_assert_ = (expressao);                                   \
        TEST_ASSERT_EQUAL_MESSAGE((esperado), err_assert_,                     \
                                  esp_err_to_name(err_assert_));               \
    } while (0)
#define ASSERT_ESP_OK(expressao)  ASSERT_ESP(ESP_OK, (expressao))

/* ---------------------------- constantes de teste --------------------------- */
#define PERIODO_TESTE_MS      100
#define PERIODO_AMOSTRAS_MS   300      /* 1º relatório só em 300 ms: dá tempo de enfileirar */
#define ESPERA_LINHA_MS       700
#define LINHAS_PERIODO        5
#define JITTER_US             25000    /* ~2,5 ticks */
#define ATRASO_ESCRITOR_MS    30
#define FILA_LINHAS_PROF      8
#define STACK_MARGEM_MIN_BYTES 256U
#define MAXIMO_FLOAT          3.4028235e38f
#define N_AMOSTRAS_FILA       3
#define VEL_FIXA_KMH          12.3f
#define PULSOS_FIXOS          42
#define TEMP_FIXA_C           31.5f
#define DUTY_FIXO             60
#define FRENAGENS_FIXAS       3

/* ============================================================================
 *  [logica] telemetria_agregar
 * ========================================================================== */

static amostra_roda_t amostra(float v, uint32_t intervalo_ms)
{
    const amostra_roda_t a = { .t_us = 0, .velocidade_kmh = v, .pulsos_total = 0, .intervalo_ms = intervalo_ms };
    return a;
}

TEST_CASE("agregar: sem amostras tudo zero", TAG_LOGICA)
{
    const telemetria_agregado_t r = telemetria_agregar(NULL, 0);
    TEST_ASSERT_EQUAL_UINT32(0, r.n);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, r.vel_media_kmh);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, r.vel_max_kmh);
}

TEST_CASE("agregar: uma amostra vira media e maximo", TAG_LOGICA)
{
    const amostra_roda_t a[] = { amostra(12.5f, 500) };
    const telemetria_agregado_t r = telemetria_agregar(a, 1);
    TEST_ASSERT_EQUAL_UINT32(1, r.n);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 12.5f, r.vel_media_kmh);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 12.5f, r.vel_max_kmh);
}

TEST_CASE("agregar: intervalos iguais dao a media simples", TAG_LOGICA)
{
    const amostra_roda_t a[] = { amostra(10.0f, 500), amostra(20.0f, 500) };
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 15.0f, telemetria_agregar(a, 2).vel_media_kmh);
}

TEST_CASE("agregar: a media e ponderada pelo tempo", TAG_LOGICA)
{
    /* 10 km/h por 100 ms e 20 km/h por 300 ms: (10*100 + 20*300) / 400 = 17,5. */
    const amostra_roda_t a[] = { amostra(10.0f, 100), amostra(20.0f, 300) };
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 17.5f, telemetria_agregar(a, 2).vel_media_kmh);
}

TEST_CASE("agregar: devolve o maximo", TAG_LOGICA)
{
    const amostra_roda_t a[] = { amostra(10.0f, 500), amostra(25.0f, 500), amostra(5.0f, 500) };
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 25.0f, telemetria_agregar(a, 3).vel_max_kmh);
}

TEST_CASE("agregar: ignora NaN, infinito e negativos", TAG_LOGICA)
{
    const amostra_roda_t a[] = { amostra(NAN, 500), amostra(INFINITY, 500), amostra(-5.0f, 500), amostra(8.0f, 500) };
    const telemetria_agregado_t r = telemetria_agregar(a, 4);
    TEST_ASSERT_EQUAL_UINT32(1, r.n);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 8.0f, r.vel_media_kmh);
}

TEST_CASE("agregar: so amostras invalidas dao tudo zero", TAG_LOGICA)
{
    const amostra_roda_t a[] = { amostra(NAN, 500), amostra(-1.0f, 500) };
    const telemetria_agregado_t r = telemetria_agregar(a, 2);
    TEST_ASSERT_EQUAL_UINT32(0, r.n);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, r.vel_media_kmh);
}

TEST_CASE("agregar: intervalos zero caem na media simples", TAG_LOGICA)
{
    const amostra_roda_t a[] = { amostra(10.0f, 0), amostra(20.0f, 0) };
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 15.0f, telemetria_agregar(a, 2).vel_media_kmh);
}

/* ============================================================================
 *  [logica] telemetria_formatar_linha
 * ========================================================================== */

static estado_bicicleta_t estado_exemplo(void)
{
    estado_bicicleta_t e = {0};
    e.velocidade_kmh = 12.34f;  e.pulsos_total = 420;  e.contador_frenagens = 3;
    e.freio_acionado = false;   e.carregador_ligado = false;
    e.assistencia_solicitada = true;  e.assistencia_ativa = true;
    e.inclinada = false;        e.temperatura_c = 31.5f;  e.motor_duty_pct = 60;
    return e;
}

static const telemetria_agregado_t AGG_EXEMPLO = { .n = 2, .vel_media_kmh = 11.84f, .vel_max_kmh = 13.06f };

TEST_CASE("formatar: texto EXATO da linha (golden test)", TAG_LOGICA)
{
    /* Se o formato mudar, este teste QUEBRA de propósito: quem lê a telemetria
     * (um script, um painel) depende dele. */
    const estado_bicicleta_t e = estado_exemplo();
    char buf[TELEMETRIA_LINHA_MAX];
    const int n = telemetria_formatar_linha(buf, sizeof(buf), 123456, &e, &AGG_EXEMPLO);
    TEST_ASSERT_TRUE(n > 0);
    TEST_ASSERT_EQUAL_STRING(
        "TEL t=123456 vel=12.3 vmed=11.8 vmax=13.1 n=2 pulsos=420 frenagens=3 "
        "freio=0 carreg=0 botao=1 assist=1 duty=60 incl=0 temp=31.5", buf);
}

TEST_CASE("formatar: o retorno e o comprimento da linha", TAG_LOGICA)
{
    const estado_bicicleta_t e = estado_exemplo();
    char buf[TELEMETRIA_LINHA_MAX];
    const int n = telemetria_formatar_linha(buf, sizeof(buf), 1, &e, &AGG_EXEMPLO);
    TEST_ASSERT_EQUAL_INT((int)strlen(buf), n);
}

TEST_CASE("formatar: arredonda para uma casa decimal", TAG_LOGICA)
{
    estado_bicicleta_t e = estado_exemplo();
    e.velocidade_kmh = 12.36f;
    char buf[TELEMETRIA_LINHA_MAX];
    (void)telemetria_formatar_linha(buf, sizeof(buf), 1, &e, &AGG_EXEMPLO);
    TEST_ASSERT_NOT_NULL(strstr(buf, "vel=12.4 "));
}

TEST_CASE("formatar: os booleanos saem como 0 e 1", TAG_LOGICA)
{
    estado_bicicleta_t e = estado_exemplo();
    e.freio_acionado = true; e.carregador_ligado = true; e.inclinada = true;
    char buf[TELEMETRIA_LINHA_MAX];
    (void)telemetria_formatar_linha(buf, sizeof(buf), 1, &e, &AGG_EXEMPLO);
    TEST_ASSERT_NOT_NULL(strstr(buf, "freio=1 carreg=1 botao=1 assist=1 "));
    TEST_ASSERT_NOT_NULL(strstr(buf, "incl=1 "));
}

TEST_CASE("formatar: buffer pequeno devolve -1 e nao estoura", TAG_LOGICA)
{
    const estado_bicicleta_t e = estado_exemplo();
    char buf[16];
    memset(buf, 0xAA, sizeof(buf));
    TEST_ASSERT_EQUAL_INT(-1, telemetria_formatar_linha(buf, 10, 1, &e, &AGG_EXEMPLO));
    for (size_t i = 10; i < sizeof(buf); i++) {                 /* além do tamanho informado */
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(0xAA, (uint8_t)buf[i], "escreveu alem do buffer");
    }
}

TEST_CASE("formatar: ponteiros NULL e tamanho zero devolvem -1", TAG_LOGICA)
{
    const estado_bicicleta_t e = estado_exemplo();
    char buf[TELEMETRIA_LINHA_MAX];
    TEST_ASSERT_EQUAL_INT(-1, telemetria_formatar_linha(NULL, sizeof(buf), 1, &e, &AGG_EXEMPLO));
    TEST_ASSERT_EQUAL_INT(-1, telemetria_formatar_linha(buf, 0, 1, &e, &AGG_EXEMPLO));
    TEST_ASSERT_EQUAL_INT(-1, telemetria_formatar_linha(buf, sizeof(buf), 1, NULL, &AGG_EXEMPLO));
    TEST_ASSERT_EQUAL_INT(-1, telemetria_formatar_linha(buf, sizeof(buf), 1, &e, NULL));
}

TEST_CASE("formatar: o pior caso (valores maximos) cabe no buffer", TAG_LOGICA)
{
    estado_bicicleta_t e = {0};
    e.velocidade_kmh = -MAXIMO_FLOAT; e.temperatura_c = -MAXIMO_FLOAT;
    e.pulsos_total = UINT32_MAX; e.contador_frenagens = UINT32_MAX; e.motor_duty_pct = UINT8_MAX;
    e.freio_acionado = e.carregador_ligado = e.assistencia_solicitada = e.assistencia_ativa = e.inclinada = true;
    const telemetria_agregado_t a = { .n = UINT32_MAX, .vel_media_kmh = -MAXIMO_FLOAT, .vel_max_kmh = -MAXIMO_FLOAT };
    char buf[TELEMETRIA_LINHA_MAX];
    const int n = telemetria_formatar_linha(buf, sizeof(buf), INT64_MAX, &e, &a);
    TEST_ASSERT_TRUE_MESSAGE(n > 0 && n < (int)TELEMETRIA_LINHA_MAX, "o pior caso nao cabe: aumente TELEMETRIA_LINHA_MAX");
}

TEST_CASE("formatar: valor NaN nao quebra a linha", TAG_LOGICA)
{
    estado_bicicleta_t e = estado_exemplo();
    e.temperatura_c = NAN;
    char buf[TELEMETRIA_LINHA_MAX];
    const int n = telemetria_formatar_linha(buf, sizeof(buf), 1, &e, &AGG_EXEMPLO);
    TEST_ASSERT_TRUE(n > 0);
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(buf, "temp=nan"), "NaN deveria sair como 'nan'");
}

/* ============================================================================
 *  [hw] ciclo de vida
 * ========================================================================== */

static void iniciar_cfg(uint32_t periodo_ms, telemetria_escritor_t escritor, void *ctx)
{
    const task_telemetria_cfg_t c = {
        .fila_telemetria = g_q_telemetria, .periodo_ms = periodo_ms,
        .escritor = escritor, .escritor_ctx = ctx,
    };
    ASSERT_ESP_OK(task_telemetria_start(&c));
}

TEST_CASE("start com cfg NULL retorna INVALID_ARG", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_telemetria_start(NULL));
}

TEST_CASE("start com fila NULL retorna INVALID_ARG", TAG_HW)
{
    const task_telemetria_cfg_t c = { .fila_telemetria = NULL };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_telemetria_start(&c));
}

TEST_CASE("start com periodo abaixo do minimo retorna INVALID_ARG", TAG_HW)
{
    const task_telemetria_cfg_t c = { .fila_telemetria = g_q_telemetria,
                                      .periodo_ms = TELEMETRIA_PERIODO_MIN_MS - portTICK_PERIOD_MS };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_telemetria_start(&c));
}

TEST_CASE("start com periodo nao multiplo do tick retorna INVALID_ARG", TAG_HW)
{
    const task_telemetria_cfg_t c = { .fila_telemetria = g_q_telemetria, .periodo_ms = 155 };
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_telemetria_start(&c));
}

TEST_CASE("start duplo retorna INVALID_STATE", TAG_HW)
{
    iniciar_cfg(PERIODO_TESTE_MS, NULL, NULL);
    fixture_silenciar_modulos(ESP_LOG_NONE);
    const task_telemetria_cfg_t c = { .fila_telemetria = g_q_telemetria };
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_telemetria_start(&c));
}

TEST_CASE("stop sem start retorna INVALID_STATE", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_STATE, task_telemetria_stop());
}

TEST_CASE("start, stop e start de novo funcionam", TAG_HW)
{
    iniciar_cfg(PERIODO_TESTE_MS, NULL, NULL);
    ASSERT_ESP_OK(task_telemetria_stop());
    iniciar_cfg(PERIODO_TESTE_MS, NULL, NULL);
}

TEST_CASE("stats com ponteiro NULL retorna INVALID_ARG", TAG_HW)
{
    ASSERT_ESP(ESP_ERR_INVALID_ARG, task_telemetria_stats_obter(NULL));
}

TEST_CASE("pilha livre vale 0 quando a task nao existe", TAG_HW)
{
    TEST_ASSERT_EQUAL_UINT32(0, task_telemetria_stack_livre_bytes());
}

/* ============================================================================
 *  [integ] com a task real e um escritor injetado
 * ========================================================================== */

typedef struct { char texto[TELEMETRIA_LINHA_MAX]; } linha_teste_t;
typedef struct { QueueHandle_t fila; uint32_t atraso_ms; } ctx_captura_t;

/* Fila ESTÁTICA (xQueueCreateStatic): criada uma vez e só esvaziada a cada
 * teste, então não vaza memória mesmo se um teste falhar no meio. */
static uint8_t     s_fila_buf[FILA_LINHAS_PROF * sizeof(linha_teste_t)];
static StaticQueue_t s_fila_ctrl;
static QueueHandle_t s_fila_linhas = NULL;
static ctx_captura_t s_ctx;

/* Escritor de teste: guarda a linha na fila (sem bloquear) e, se pedido,
 * "demora" para simular uma UART lenta. */
static void escritor_captura(const char *linha, size_t tamanho, void *ctx)
{
    ctx_captura_t *c = (ctx_captura_t *)ctx;
    linha_teste_t l = {0};
    const size_t m = (tamanho < sizeof(l.texto) - 1U) ? tamanho : sizeof(l.texto) - 1U;
    memcpy(l.texto, linha, m);
    (void)xQueueSend(c->fila, &l, 0);
    if (c->atraso_ms > 0U) {
        vTaskDelay(MS_PARA_TICKS_CEIL(c->atraso_ms));
    }
}

static void preparar_captura(uint32_t atraso_ms)
{
    if (s_fila_linhas == NULL) {
        s_fila_linhas = xQueueCreateStatic(FILA_LINHAS_PROF, sizeof(linha_teste_t), s_fila_buf, &s_fila_ctrl);
    }
    TEST_ASSERT_NOT_NULL(s_fila_linhas);
    xQueueReset(s_fila_linhas);
    s_ctx.fila = s_fila_linhas;
    s_ctx.atraso_ms = atraso_ms;
}

static void iniciar_captura(uint32_t periodo_ms, uint32_t atraso_ms)
{
    preparar_captura(atraso_ms);
    iniciar_cfg(periodo_ms, escritor_captura, &s_ctx);
}

static bool receber_linha(linha_teste_t *l, int espera_ms)
{
    return xQueueReceive(s_fila_linhas, l, pdMS_TO_TICKS(espera_ms)) == pdTRUE;
}

static long long tempo_da_linha(const linha_teste_t *l)
{
    const char *p = strstr(l->texto, " t=");
    return (p == NULL) ? -1LL : strtoll(p + 3, NULL, 10);
}

TEST_CASE("a task emite uma linha por ciclo, comecando por TEL", TAG_INTEG)
{
    iniciar_captura(PERIODO_TESTE_MS, 0);
    for (int i = 0; i < 3; i++) {
        linha_teste_t l;
        TEST_ASSERT_TRUE_MESSAGE(receber_linha(&l, ESPERA_LINHA_MS), "linha nao chegou");
        TEST_ASSERT_EQUAL_INT(0, strncmp(l.texto, "TEL t=", 6));
    }
}

TEST_CASE("o periodo e fixo entre as linhas", TAG_INTEG)
{
    iniciar_captura(PERIODO_TESTE_MS, 0);
    long long anterior = -1;
    for (int i = 0; i < LINHAS_PERIODO; i++) {
        linha_teste_t l;
        TEST_ASSERT_TRUE(receber_linha(&l, ESPERA_LINHA_MS));
        const long long t = tempo_da_linha(&l);
        if (anterior >= 0) {
            const long long dif_us = (t - anterior) * 1000LL - (long long)PERIODO_TESTE_MS * 1000LL;
            TEST_ASSERT_TRUE_MESSAGE(llabs(dif_us) < JITTER_US, "periodo entre linhas fora do esperado");
        }
        anterior = t;
    }
}

TEST_CASE("o periodo NAO acumula atraso com um escritor lento", TAG_INTEG)
{
    /* O escritor demora 30 ms por linha (uma UART lenta). Com vTaskDelay, cada
     * ciclo duraria ~130 ms; com xTaskDelayUntil continua em 100 ms. */
    iniciar_captura(PERIODO_TESTE_MS, ATRASO_ESCRITOR_MS);
    long long primeiro = -1, ultimo = -1;
    for (int i = 0; i < LINHAS_PERIODO; i++) {
        linha_teste_t l;
        TEST_ASSERT_TRUE(receber_linha(&l, ESPERA_LINHA_MS));
        const long long t = tempo_da_linha(&l);
        if (primeiro < 0) { primeiro = t; }
        ultimo = t;
    }
    const long long erro_us = ((ultimo - primeiro) - (long long)(LINHAS_PERIODO - 1) * PERIODO_TESTE_MS) * 1000LL;
    TEST_ASSERT_TRUE_MESSAGE(llabs(erro_us) < JITTER_US, "atraso acumulado: o periodo nao esta fixo");
}

TEST_CASE("a linha traz os valores numericos do bike_state", TAG_INTEG)
{
    ASSERT_ESP_OK(bike_state_set_velocidade(VEL_FIXA_KMH, PULSOS_FIXOS));
    ASSERT_ESP_OK(bike_state_set_temperatura(TEMP_FIXA_C));
    ASSERT_ESP_OK(bike_state_set_assistencia(true, DUTY_FIXO));
    for (int i = 0; i < FRENAGENS_FIXAS; i++) { ASSERT_ESP_OK(bike_state_incrementar_frenagens()); }
    iniciar_captura(PERIODO_TESTE_MS, 0);

    linha_teste_t l;
    TEST_ASSERT_TRUE(receber_linha(&l, ESPERA_LINHA_MS));
    TEST_ASSERT_NOT_NULL(strstr(l.texto, "vel=12.3 "));
    TEST_ASSERT_NOT_NULL(strstr(l.texto, "pulsos=42 "));
    TEST_ASSERT_NOT_NULL(strstr(l.texto, "frenagens=3 "));
    TEST_ASSERT_NOT_NULL(strstr(l.texto, "duty=60 "));
    TEST_ASSERT_NOT_NULL(strstr(l.texto, "temp=31.5"));
}

TEST_CASE("a linha traz as flags do bike_state", TAG_INTEG)
{
    ASSERT_ESP_OK(bike_state_set_freio(true, true));
    ASSERT_ESP_OK(bike_state_set_inclinada(true));
    ASSERT_ESP_OK(bike_state_set_assistencia_solicitada(true));
    ASSERT_ESP_OK(bike_state_set_assistencia(true, DUTY_FIXO));
    iniciar_captura(PERIODO_TESTE_MS, 0);

    linha_teste_t l;
    TEST_ASSERT_TRUE(receber_linha(&l, ESPERA_LINHA_MS));
    TEST_ASSERT_NOT_NULL(strstr(l.texto, "freio=1 carreg=1 botao=1 assist=1 "));
    TEST_ASSERT_NOT_NULL(strstr(l.texto, "incl=1 "));
}

TEST_CASE("as amostras da Roda viram media e maximo na linha", TAG_INTEG)
{
    iniciar_captura(PERIODO_AMOSTRAS_MS, 0);                 /* 1º relatório só em 300 ms */
    const amostra_roda_t a1 = amostra(10.0f, 500), a2 = amostra(20.0f, 500);
    TEST_ASSERT_TRUE(xQueueSend(g_q_telemetria, &a1, 0) == pdTRUE);
    TEST_ASSERT_TRUE(xQueueSend(g_q_telemetria, &a2, 0) == pdTRUE);

    linha_teste_t l;
    TEST_ASSERT_TRUE(receber_linha(&l, ESPERA_LINHA_MS));
    TEST_ASSERT_NOT_NULL(strstr(l.texto, "vmed=15.0 vmax=20.0 n=2 "));
}

TEST_CASE("sem amostras da Roda a linha mostra n=0", TAG_INTEG)
{
    iniciar_captura(PERIODO_TESTE_MS, 0);
    linha_teste_t l;
    TEST_ASSERT_TRUE(receber_linha(&l, ESPERA_LINHA_MS));
    TEST_ASSERT_NOT_NULL(strstr(l.texto, "vmed=0.0 vmax=0.0 n=0 "));
}

TEST_CASE("a fila da Roda e esvaziada e as amostras sao contadas", TAG_INTEG)
{
    iniciar_captura(PERIODO_AMOSTRAS_MS, 0);
    for (int i = 0; i < N_AMOSTRAS_FILA; i++) {
        const amostra_roda_t a = amostra(5.0f, 500);
        TEST_ASSERT_TRUE(xQueueSend(g_q_telemetria, &a, 0) == pdTRUE);
    }
    linha_teste_t l;
    TEST_ASSERT_TRUE(receber_linha(&l, ESPERA_LINHA_MS));

    TEST_ASSERT_EQUAL_UINT(0, uxQueueMessagesWaiting(g_q_telemetria));
    task_telemetria_stats_t st;
    ASSERT_ESP_OK(task_telemetria_stats_obter(&st));
    TEST_ASSERT_EQUAL_UINT32(N_AMOSTRAS_FILA, st.amostras_consumidas);
}

TEST_CASE("sem o bike_state a task nao emite linha e conta a falha", TAG_INTEG)
{
    iniciar_captura(PERIODO_TESTE_MS, 0);
    fixture_silenciar_modulos(ESP_LOG_NONE);                 /* o LOGE de falha é esperado */
    ASSERT_ESP_OK(bike_state_deinit());                      /* antes do 1º ciclo */
    vTaskDelay(pdMS_TO_TICKS(4 * PERIODO_TESTE_MS));

    task_telemetria_stats_t st;
    ASSERT_ESP_OK(task_telemetria_stats_obter(&st));
    TEST_ASSERT_EQUAL_UINT32(0, st.linhas_enviadas);
    TEST_ASSERT_TRUE_MESSAGE(st.falhas >= 2, "esperava falhas contadas");
    ASSERT_ESP_OK(task_telemetria_stop());                   /* continua viva */
}

TEST_CASE("o escritor padrao (console) tambem funciona", TAG_INTEG)
{
    iniciar_cfg(PERIODO_TESTE_MS, NULL, NULL);               /* escritor NULL = console */
    vTaskDelay(pdMS_TO_TICKS(3 * PERIODO_TESTE_MS));
    task_telemetria_stats_t st;
    ASSERT_ESP_OK(task_telemetria_stats_obter(&st));
    TEST_ASSERT_TRUE_MESSAGE(st.linhas_enviadas >= 2, "o console deveria ter recebido linhas (veja 'TEL t=' no monitor)");
}

TEST_CASE("depois do stop nao saem mais linhas", TAG_INTEG)
{
    iniciar_captura(PERIODO_TESTE_MS, 0);
    linha_teste_t l;
    TEST_ASSERT_TRUE(receber_linha(&l, ESPERA_LINHA_MS));
    ASSERT_ESP_OK(task_telemetria_stop());
    xQueueReset(s_fila_linhas);
    vTaskDelay(pdMS_TO_TICKS(3 * PERIODO_TESTE_MS));
    TEST_ASSERT_EQUAL_UINT(0, uxQueueMessagesWaiting(s_fila_linhas));
}

TEST_CASE("a pilha da task tem sobra depois de varios ciclos", TAG_INTEG)
{
    iniciar_captura(PERIODO_TESTE_MS, 0);
    for (int i = 0; i < 3; i++) {
        linha_teste_t l;
        TEST_ASSERT_TRUE(receber_linha(&l, ESPERA_LINHA_MS));
    }
    TEST_ASSERT_TRUE_MESSAGE(task_telemetria_stack_livre_bytes() >= STACK_MARGEM_MIN_BYTES,
                             "pilha apertada: aumente STACK_TELEMETRIA_BYTES");
}

/*
 * ============================================================================
 *  O QUE OBSERVAR AO RODAR
 * ============================================================================
 *  1. Rode por tag: [task_telemetria][logica] (17), [hw] (9), [integ] (12):
 *     38 testes novos. Depois "*" no app do tasks: 181 testes.
 *  2. No teste do escritor padrão, o monitor mostra linhas reais:
 *        TEL t=14520 vel=20.0 vmed=0.0 vmax=0.0 n=0 pulsos=0 frenagens=0 ...
 *     (vel=20.0 é o valor que a fixture grava no estado inicial).
 *  3. Dica: no monitor, filtre por "TEL" para ver só a telemetria.
 *
 * ============================================================================
 *  ARMADILHAS COMUNS
 * ============================================================================
 *  1. sprintf em vez de snprintf: um valor inesperado estoura o buffer da
 *     pilha. Sempre snprintf, e confira o retorno.
 *  2. Enviar a linha truncada: o receptor lê um valor cortado como se fosse
 *     verdadeiro. Descarte e conte.
 *  3. vTaskDelay em task periódica: o tempo de escrita na UART se soma ao
 *     período (drift).
 *  4. Bloquear a Roda ou a Freio esperando a Telemetria: a de menor
 *     prioridade nunca pode atrasar as de segurança.
 *  5. Mudar o formato sem avisar o receptor: por isso existe o golden test.
 *  6. printf com várias chamadas por linha: um log de outra task entra no
 *     meio. Uma chamada por linha.
 *  7. Pilha pequena: snprintf com float consome muito. Meça.
 *  8. Esquecer o fuso entre float e double nos varargs (%f espera double):
 *     o cast (double) evita aviso e valor errado.
 *
 * ============================================================================
 *  EXERCÍCIO SUGERIDO
 * ============================================================================
 *  Crie um escritor para uma UART DEDICADA (por exemplo UART2): instale o
 *  driver (uart_driver_install), configure os pinos pelo menuconfig e escreva
 *  com uart_write_bytes. Escreva ANTES um teste com o escritor de captura
 *  mostrando que a task não muda: só o destino. Pergunta: que parte do
 *  projeto você não precisou alterar, e por que a injeção de dependência
 *  torna isso possível?
 * ============================================================================
 */