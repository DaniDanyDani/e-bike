cmake_minimum_required(VERSION 3.16)

# Este app de teste precisa do componente sob teste (a pasta pai) E das
# dependências reais dele: a Task Freio usa bike_state, actuators e sensors.
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/.."
    "${CMAKE_CURRENT_LIST_DIR}/../../bike_state"
    "${CMAKE_CURRENT_LIST_DIR}/../../actuators"
    "${CMAKE_CURRENT_LIST_DIR}/../../sensors")

set(COMPONENTS main)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(test_tasks)