idf_component_register(SRCS "WIFISTA.c"
                    INCLUDE_DIRS "include"
                    REQUIRES driver esp_wifi esp_event esp_netif nvs_flash lwip log)