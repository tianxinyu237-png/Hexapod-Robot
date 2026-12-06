idf_component_register(SRCS "main.c" "uart_bridge.c"
                    INCLUDE_DIRS "."
                    REQUIRES WIFISTA CAMERA nvs_flash log)
