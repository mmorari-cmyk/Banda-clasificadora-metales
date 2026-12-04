idf_component_register(SRCS "web_ui.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_wifi esp_event esp_netif nvs_flash esp_http_server
                                inductive servo motor adc_sampler jitter_timer)
