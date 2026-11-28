idf_component_register(
    SRCS main.c wifi.c robots.c consola.c hmi.c tcp.c
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_uart esp_timer esp_wifi esp_netif esp_event nvs_flash lwip esp_http_server
    EMBED_TXTFILES index.html
)
