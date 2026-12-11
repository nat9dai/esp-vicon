idf_component_register(
    SRCS "main.c" "vicon_udp.c"
    REQUIRES esp_driver_uart esp_wifi esp_netif esp_event esp_timer nvs_flash lwip
)
