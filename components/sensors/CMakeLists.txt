# REQUIRES freertos (público): sensors_irq.h expõe QueueHandle_t, então quem
# incluir o header precisa enxergar os headers do FreeRTOS.
# esp_timer: esp_timer_get_time() dentro das ISRs (é seguro em ISR).
idf_component_register(
    SRCS "sensors.c" "sensors_irq.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "private_include"
    REQUIRES freertos
    PRIV_REQUIRES esp_adc esp_driver_gpio esp_timer log
)