# ============================================================================
# CMakeLists.txt (raiz do app de teste do actuators). Trata-se de um projeto
# ESP-IDF completo, independente do projeto principal, com build/ e sdkconfig
# próprios (nenhum dos dois é versionado).
# ============================================================================
cmake_minimum_required(VERSION 3.16)

# EXTRA_COMPONENT_DIRS: acrescenta diretórios à busca de componentes.
# Aponta para a pasta pai (components/actuators), que é o componente sob
# teste. Sem esta linha o app de teste não encontraria o actuators, pois ele
# não está em uma pasta "components/" desta raiz.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/..")

# COMPONENTS main: compila apenas "main" e suas dependências declaradas
# (actuators, unity, drivers GPIO e LEDC, freertos...). Sem esta restrição o
# ESP-IDF compilaria dezenas de componentes desnecessários (Wi-Fi,
# Bluetooth...) e o build seria consideravelmente mais lento. Deve preceder a
# inclusão de project.cmake.
set(COMPONENTS main)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(test_actuators)
