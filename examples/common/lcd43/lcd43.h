/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include "esp_board_manager_includes.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_ops.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LCD43_WIDTH 480
#define LCD43_HEIGHT 800

#ifdef CONFIG_ESP_BOARD_DEV_DISPLAY_LCD_SUPPORT
esp_err_t lcd43_panel_init(esp_lcd_panel_handle_t *panel, esp_lcd_panel_io_handle_t *io);
esp_err_t lcd43_backlight_on(void);
esp_err_t lcd43_touch_init(esp_lcd_touch_handle_t *touch);
#endif

esp_codec_dev_handle_t lcd43_codec_init(const char *device);

#ifdef CONFIG_ESP_BOARD_DEV_FS_FAT_SUPPORT
esp_err_t lcd43_mount_sd(void);
#endif

#ifdef __cplusplus
}
#endif
