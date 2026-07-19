

set(requires esp-tls nvs_flash esp_event esp_netif esp_http_client esp_wifi 
             protocol_examples_common
             esp_driver_uart esp_driver_gpio esp_timer)
idf_build_get_property(target IDF_TARGET)

if(${target} STREQUAL "linux")
    list(APPEND requires esp_stubs)
endif()

idf_component_register(SRCS "main.c" "wifi.c" "uart.c" "SEN0586.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES ${requires})
