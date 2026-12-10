idf_component_register(
    SRC_DIRS "."
    PRIV_INCLUDE_DIRS "." "../../private_include"
    PRIV_REQUIRES unity sensors esp_driver_gpio freertos esp_timer
    WHOLE_ARCHIVE
)