idf_component_register(
    SRCS "main.c" "mq2.c" "gas_monitor.c" "status_led.c" "wifi_ap.c" "web_server.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_adc esp_wifi esp_netif esp_event esp_http_server esp_timer nvs_flash
    EMBED_TXTFILES "index.html")
