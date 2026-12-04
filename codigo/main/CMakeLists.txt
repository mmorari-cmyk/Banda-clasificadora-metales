idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_timer esp_driver_gpio
                                inductive servo motor adc_sampler jitter_timer cli oled web_ui)
