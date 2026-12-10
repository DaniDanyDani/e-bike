# REQUIRES bike_state (público): task_telemetria.h expõe estado_bicicleta_t.
idf_component_register(
    SRCS "task_freio.c" "task_roda.c" "task_inclinacao.c"
         "task_assistencia.c" "task_telemetria.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos bike_state
    PRIV_REQUIRES actuators sensors esp_timer log
)