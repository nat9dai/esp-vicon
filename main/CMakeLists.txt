idf_component_register(
    SRCS "main.c"
    REQUIRES esp_driver_uart esp_wifi esp_netif esp_event nvs_flash lwip
)
