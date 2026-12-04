idf_component_register(SRCS "cli.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_uart esp_hw_support
                                ring_buffer servo motor inductive jitter_timer adc_sampler)
