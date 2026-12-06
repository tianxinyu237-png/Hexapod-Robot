idf_component_register(SRCS "CAMERA.c"
                    INCLUDE_DIRS "include"
                    REQUIRES driver espressif__esp32-camera esp_timer lwip log)
