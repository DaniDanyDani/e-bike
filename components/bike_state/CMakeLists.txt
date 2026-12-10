# ============================================================================
# CMakeLists.txt do componente bike_state
#
#  SRCS             -> arquivos .c compilados neste componente.
#  INCLUDE_DIRS     -> cabeçalhos visíveis aos componentes que dependem deste
#                      (API pública, include/bike_state.h).
#  PRIV_INCLUDE_DIRS-> cabeçalhos visíveis apenas dentro deste componente.
#                      Aqui: private_include/ (ponto de teste). Outros
#                      componentes não enxergam esta pasta; o app de teste a
#                      adiciona explicitamente, de forma deliberada.
#  PRIV_REQUIRES    -> dependências usadas apenas nos .c (freertos, log,
#                      esp_timer); não são propagadas a quem depende deste
#                      componente. A API pública requer somente esp_err.h,
#                      fornecido pelo componente esp_common, sempre presente.
#                      Nenhum Kconfig.projbuild: o componente não possui
#                      opções configuráveis.
# ============================================================================
idf_component_register(
    SRCS "bike_state.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "private_include"
    PRIV_REQUIRES freertos log esp_timer
)