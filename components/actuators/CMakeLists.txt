# ============================================================================
# CMakeLists.txt do componente actuators
#
#  SRCS              -> arquivos .c compilados neste componente.
#  INCLUDE_DIRS      -> cabeçalhos visíveis aos componentes que dependem deste
#                       (API pública, include/actuators.h).
#  PRIV_INCLUDE_DIRS -> cabeçalhos visíveis apenas dentro deste componente:
#                       private_include/actuators_private.h (pinos e recursos
#                       do LEDC). O app de teste adiciona esta pasta de forma
#                       explícita e deliberada.
#  PRIV_REQUIRES     -> dependências usadas apenas no .c (drivers GPIO e LEDC,
#                       log, freertos); não são propagadas a quem depende deste
#                       componente. A API pública requer somente esp_err.h
#                       (esp_common) e sdkconfig.h, sempre disponíveis.
#
# O Kconfig.projbuild na raiz do componente é lido automaticamente pelo
# menuconfig; não é necessário listá-lo aqui.
# ============================================================================
idf_component_register(
    SRCS "actuators.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "private_include"
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc log freertos
)
