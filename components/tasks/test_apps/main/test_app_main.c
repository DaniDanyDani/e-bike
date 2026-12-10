/*
 * ============================================================================
 *  test_app_main.c  -  Ponto de entrada do app de testes do tasks
 * ============================================================================
 *
 *  PAPEL NA ARQUITETURA
 *    No app de teste, `app_main` não executa o firmware da bicicleta: apenas
 *    entrega o controle ao menu interativo do Unity, que executa os
 *    `TEST_CASE` registrados em test_task_freio.c, test_task_roda.c,
 *    test_task_inclinacao.c, test_task_assistencia.c e
 *    test_task_telemetria.c. A montagem comum está em test_fixture.c.
 *
 *  CONTEXTO QUE IMPLEMENTA
 *    Task principal do ESP-IDF (`main`), na qual o Unity executa os testes.
 *
 *  RECURSOS COMPARTILHADOS
 *    Nenhum neste arquivo. A UART do console é lida pelo menu do Unity.
 *
 *  UTILIZAÇÃO
 *    Após "idf.py flash monitor", pressionar Enter no monitor. O menu lista
 *    todos os TEST_CASE e aceita, por exemplo:
 *      [task_freio]          -> executa todos os testes da Task Freio
 *      [logica], [hw], [integ] -> executa o grupo indicado, em todas as tasks
 *      *                     -> executa todos
 *      3                     -> executa o teste de índice 3
 *      "nome"                -> executa o teste com esse nome entre aspas
 *    As etiquetas de cada teste têm o formato "[task_<nome>][<grupo>]".
 *
 *  RESTRIÇÕES DE EXECUÇÃO
 *    O menu lê a UART por consulta periódica (*polling*) e monopoliza a CPU 0;
 *    por isso sdkconfig.defaults desativa a verificação da task IDLE da CPU 0
 *    pelo *task watchdog* (CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0=n).
 * ============================================================================
 */
#include "unity.h"

/**
 * @brief Ponto de entrada do app de teste: inicia o menu interativo do Unity.
 *
 * @par Contexto de execução
 * Task principal do ESP-IDF (`main`). Não retorna: `unity_run_menu` permanece
 * aguardando comandos pela serial.
 *
 * @par Recursos compartilhados
 * Nenhum (a UART do console é usada pelo Unity).
 *
 * @par Chamada por
 * Inicialização do ESP-IDF, após a partida do escalonador.
 */
void app_main(void) {
    /* unity_run_menu: imprime o menu e aguarda comandos pela serial. A espera
     * ocorre dentro do Unity, que lê a UART por consulta periódica (*polling*)
     * e ocupa a CPU 0 (consulte sdkconfig.defaults). */
    unity_run_menu();
}
