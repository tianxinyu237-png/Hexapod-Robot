idf_component_register(SRCS "netcfg_cred.c" "netcfg_sta.c" "netcfg_prov.c" "netdiscover.c"
                    INCLUDE_DIRS "include"
                    EMBED_TXTFILES "index.html"
                    REQUIRES nvs_flash esp_wifi esp_event esp_netif esp_timer
                             esp_http_server esp_system log lwip)
