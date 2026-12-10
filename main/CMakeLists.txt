# Todas as dependências são PRIV: o main não exporta nada para ninguém.
idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES freertos bike_state actuators sensors tasks log esp_system
)