# ============================================================================
# Componente actuators
#
# Kconfig.projbuild na raiz do componente é lido automaticamente pelo
# menuconfig: não precisa listar aqui.
# ============================================================================
idf_component_register(
    SRCS "actuators.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "private_include"
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc log freertos
)