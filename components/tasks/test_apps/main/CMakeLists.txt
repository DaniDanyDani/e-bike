idf_component_register(
    SRC_DIRS "."
    PRIV_INCLUDE_DIRS "."
    PRIV_REQUIRES unity tasks bike_state actuators sensors esp_driver_gpio esp_timer freertos
    WHOLE_ARCHIVE
)