# ============================================================================
# CMakeLists.txt do componente "main" do app de teste do actuators.
#
# SRC_DIRS "."      : compila todo .c da pasta; novos test_*.c entram no build
#                     sem editar este arquivo.
# PRIV_INCLUDE_DIRS : "../../private_include" dá acesso às constantes internas
#                     do actuators (pinos, modo e canal do LEDC, níveis do
#                     alerta), necessárias para ler de volta o hardware.
# PRIV_REQUIRES     : unity (framework de teste), actuators (componente sob
#                     teste), esp_driver_gpio e esp_driver_ledc (o teste lê o
#                     pino com gpio_get_level e o duty com ledc_get_duty para
#                     confirmar o efeito físico) e freertos (vTaskDelay).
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
    PRIV_REQUIRES unity actuators esp_driver_gpio esp_driver_ledc freertos
    WHOLE_ARCHIVE
)
