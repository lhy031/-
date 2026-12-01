idf_component_register(
    SRCS "main.c" "audio_i2s.c" "link_core.c" "link_uart.c" "net_socket.c" "tls_socket.c" "wifi_native.c" "system_native.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_driver_uart esp_driver_i2s esp_event esp_netif esp-tls esp_timer esp_wifi lwip mbedtls nvs_flash
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wno-error=volatile
    -Wno-error=deprecated-enum-enum-conversion
    -Wno-error=unused-variable
)
