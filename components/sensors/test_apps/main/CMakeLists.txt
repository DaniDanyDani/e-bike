# ============================================================================
# CMakeLists.txt do componente "main" do app de teste do sensors.
#
# SRC_DIRS "."      : compila todo .c da pasta (test_app_main.c,
#                     test_sensors.c, test_sensors_irq.c); novos test_*.c
#                     entram no build sem editar este arquivo.
# PRIV_INCLUDE_DIRS : "." (test_common.h) e "../../private_include", que dá
#                     acesso às constantes internas do sensors (pinos,
#                     polaridades, janela de tensão válida), necessárias para
#                     acionar os pinos em laço de retorno e testar limites.
# PRIV_REQUIRES     : unity (framework de teste), sensors (componente sob
#                     teste), esp_driver_gpio (laço de retorno com
#                     gpio_set_level), freertos (filas e vTaskDelay) e
#                     esp_timer (esp_timer_get_time nos testes de evento).
#
# WHOLE_ARCHIVE (requisito para o registro dos testes)
#   TEST_CASE registra cada teste por meio de um construtor estático: nenhum
#   código chama as funções de teste diretamente. Ao montar a biblioteca
#   estática, o *linker* descarta os objetos que nenhum outro código
#   referencia. Sem WHOLE_ARCHIVE o build conclui com sucesso, mas o menu do
#   Unity aparece vazio. WHOLE_ARCHIVE instrui o *linker* a manter todos os
#   objetos.
# ============================================================================
idf_component_register(
    SRC_DIRS "."
    PRIV_INCLUDE_DIRS "." "../../private_include"
    PRIV_REQUIRES unity sensors esp_driver_gpio freertos esp_timer
    WHOLE_ARCHIVE
)
