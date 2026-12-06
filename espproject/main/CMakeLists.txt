idf_component_register(SRCS "main.c" "uart_bridge.c"
                    INCLUDE_DIRS "."
                    REQUIRES CAMERA NETCFG nvs_flash log)
