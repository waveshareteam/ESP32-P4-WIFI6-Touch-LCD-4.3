idf_component_register(SRCS "lcd43.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_board_manager gen_bmgr_codes esp_lcd esp_driver_ledc esp_driver_i2s)
