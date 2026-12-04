idf_component_register(SRCS "jitter_timer.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_gpio esp_driver_gptimer esp_timer ring_buffer)
