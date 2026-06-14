idf_component_register(
    SRCS "main.c" "receiver_wifi.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES aircraft_table compat_json esp_event esp_http_server esp_netif esp_timer esp_wifi modes_decode modes_demod nvs_flash xtrsdr_librtlsdr
)
