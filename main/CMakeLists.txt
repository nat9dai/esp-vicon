idf_component_register(
    SRCS "main.c" "mocap.c"
    REQUIRES esp_driver_uart esp_wifi esp_netif esp_event esp_timer nvs_flash lwip
)
