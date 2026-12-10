# ============================================================================
# CMakeLists.txt do componente main (aplicação)
#
#  SRCS          -> main.c (ordem de inicialização e diagnóstico periódico).
#  INCLUDE_DIRS  -> "." (a própria pasta). O main não exporta cabeçalhos:
#                   nenhum componente depende dele.
#  PRIV_REQUIRES -> todas as dependências são privadas, pois o main não
#                   exporta nada para outros componentes:
#                     freertos   : filas estáticas e vTaskDelay;
#                     bike_state : bike_state_init;
#                     actuators  : actuators_init e os CONFIG_BIKE_GPIO_* dos
#                                  atuadores (conferência de pinos);
#                     sensors    : sensors_init, sensors_irq_init,
#                                  sensors_eventos_perdidos_obter;
#                     tasks      : task_*_start, estatísticas e tamanhos de
#                                  fila (tasks_config.h);
#                     log        : ESP_LOGx;
#                     esp_system : esp_get_free_heap_size e
#                                  esp_get_minimum_free_heap_size.
#
# O componente main é localizado automaticamente pelo project.cmake do
# ESP-IDF (pasta main/ da raiz do projeto), assim como os componentes da
# pasta components/; o CMakeLists.txt da raiz não precisa de
# EXTRA_COMPONENT_DIRS. O Kconfig.projbuild desta pasta é lido
# automaticamente pelo menuconfig; não é necessário listá-lo aqui.
# ============================================================================
idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES freertos bike_state actuators sensors tasks log esp_system
)
