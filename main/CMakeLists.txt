idf_component_register(SRCS "main.cpp"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_wifi esp_netif esp_event esp_http_server lwip
                                     nvs_flash esp_timer esp_driver_pcnt esp_driver_gpio)


