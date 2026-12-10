# ============================================================================
# CMakeLists.txt do componente sensors
#
#  SRCS              -> sensors.c (inclinação e temperatura por ADC) e
#                       sensors_irq.c (ISRs do freio, do botão e do Hall).
#  INCLUDE_DIRS      -> cabeçalhos visíveis aos componentes que dependem deste
#                       (API pública: include/sensors.h, include/sensors_irq.h).
#  PRIV_INCLUDE_DIRS -> cabeçalhos visíveis apenas dentro deste componente:
#                       private_include/sensors_private.h (pinos, polaridades,
#                       janelas). O app de teste adiciona esta pasta de forma
#                       explícita e deliberada.
#  REQUIRES          -> freertos é dependência pública: sensors_irq.h expõe
#                       QueueHandle_t, de modo que quem inclui o cabeçalho
#                       precisa enxergar os cabeçalhos do FreeRTOS.
#  PRIV_REQUIRES     -> dependências usadas apenas nos .c, não propagadas a
#                       quem depende deste componente: esp_adc (ADC oneshot e
#                       calibração), esp_driver_gpio, esp_timer
#                       (esp_timer_get_time nas ISRs, função segura em ISR) e
#                       log.
#
# O Kconfig.projbuild na raiz do componente é lido automaticamente pelo
# menuconfig; não é necessário listá-lo aqui.
# ============================================================================
idf_component_register(
    SRCS "sensors.c" "sensors_irq.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "private_include"
    REQUIRES freertos
    PRIV_REQUIRES esp_adc esp_driver_gpio esp_timer log
)
