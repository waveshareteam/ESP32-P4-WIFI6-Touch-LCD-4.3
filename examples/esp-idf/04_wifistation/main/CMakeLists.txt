idf_component_register(SRCS "station_example_main.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES gen_bmgr_codes esp_board_manager esp_wifi esp_event
                                     esp_netif lwip nvs_flash)

# ESP-Hosted owns SDIO. Only the selected board identity is needed here.
# Do not force the unused device and peripheral registries into the 1 MiB app.
idf_component_set_property(espressif__esp_board_manager WHOLE_ARCHIVE FALSE)
idf_component_set_property(gen_bmgr_codes WHOLE_ARCHIVE FALSE)
