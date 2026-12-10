# ============================================================================
# CMakeLists.txt do componente "main" do app de teste.
#
# SRC_DIRS "."      : compila todo .c da pasta. Em apps de teste a prática é
#                     aceitável (e recomendada pela documentação do ESP-IDF),
#                     pois novos test_*.c entram no build sem editar este
#                     arquivo.
# PRIV_INCLUDE_DIRS : "../../private_include" contém o cabeçalho de ponto de
#                     teste do bike_state (caminho relativo a esta pasta main/).
# PRIV_REQUIRES     : unity (framework de teste), bike_state (componente sob
#                     teste), freertos e esp_timer (usados diretamente pelos
#                     testes).
#
# WHOLE_ARCHIVE (requisito para o registro dos testes)
#   TEST_CASE registra cada teste por meio de um construtor estático: nenhum
#   código chama as funções de teste diretamente. Ao montar a biblioteca
#   estática, o *linker* descarta os objetos que nenhum outro código
#   referencia. Sem WHOLE_ARCHIVE o build conclui com sucesso, mas o menu do
#   Unity aparece vazio, o que pode ser confundido com defeito do framework.
#   WHOLE_ARCHIVE instrui o *linker* a manter todos os objetos.
# ============================================================================
idf_component_register(
    SRC_DIRS "."
    PRIV_INCLUDE_DIRS "." "../../private_include"
    PRIV_REQUIRES unity bike_state freertos esp_timer
    WHOLE_ARCHIVE
)