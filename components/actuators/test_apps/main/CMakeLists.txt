# Mesma estrutura do bike_state. Diferenças:
#  - "../../private_include" dá acesso às constantes internas (pinos, LEDC)
#  - esp_driver_gpio / esp_driver_ledc: o teste lê o pino (gpio_get_level)
#    e o duty (ledc_get_duty) para confirmar o efeito físico.
#  - WHOLE_ARCHIVE: obrigatório para o Unity achar os TEST_CASE (ver o
#    comentário no CMakeLists do bike_state).
idf_component_register(
    SRC_DIRS "."
    PRIV_INCLUDE_DIRS "." "../../private_include"
    PRIV_REQUIRES unity actuators esp_driver_gpio esp_driver_ledc freertos
    WHOLE_ARCHIVE
)