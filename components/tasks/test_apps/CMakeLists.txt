# ============================================================================
# CMakeLists.txt (raiz do app de teste do tasks). Trata-se de um projeto
# ESP-IDF completo, independente do projeto principal, com build/ e sdkconfig
# próprios (nenhum dos dois é versionado).
# ============================================================================
cmake_minimum_required(VERSION 3.16)

# EXTRA_COMPONENT_DIRS: acrescenta diretórios à busca de componentes.
# O app precisa do componente sob teste (a pasta pai, components/tasks) e das
# dependências reais dele: as cinco tasks usam bike_state, actuators e
# sensors, que não estão em uma pasta "components/" desta raiz.
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/.."
    "${CMAKE_CURRENT_LIST_DIR}/../../bike_state"
    "${CMAKE_CURRENT_LIST_DIR}/../../actuators"
    "${CMAKE_CURRENT_LIST_DIR}/../../sensors")

# COMPONENTS main: compila apenas "main" e suas dependências declaradas,
# evitando a compilação de componentes desnecessários (Wi-Fi, Bluetooth...).
# Deve preceder a inclusão de project.cmake.
set(COMPONENTS main)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(test_tasks)
