# ============================================================================
# CMakeLists.txt do componente "main" do app de teste do tasks.
#
# SRC_DIRS "."      : compila todo .c da pasta (test_app_main.c,
#                     test_fixture.c e os cinco test_task_*.c).
# PRIV_INCLUDE_DIRS : "." (test_fixture.h). As funções puras testadas
#                     (por exemplo, `assistencia_decidir`) são declaradas nos
#                     cabeçalhos públicos de components/tasks/include.
# PRIV_REQUIRES     : unity (framework de teste), tasks (componente sob
#                     teste), bike_state, actuators e sensors (montados pela
#                     fixture), esp_driver_gpio (laço de retorno), esp_timer
#                     (carimbos de tempo dos eventos) e freertos (filas).
#
# WHOLE_ARCHIVE (requisito para o registro dos testes)
#   TEST_CASE registra cada teste por meio de um construtor estático: nenhum
#   código chama as funções de teste diretamente. Sem WHOLE_ARCHIVE o
#   *linker* descartaria esses objetos e o menu do Unity apareceria vazio.
# ============================================================================
idf_component_register(
    SRC_DIRS "."
    PRIV_INCLUDE_DIRS "."
    PRIV_REQUIRES unity tasks bike_state actuators sensors esp_driver_gpio esp_timer freertos
    WHOLE_ARCHIVE
)
