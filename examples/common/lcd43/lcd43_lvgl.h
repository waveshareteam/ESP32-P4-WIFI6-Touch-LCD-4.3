/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include "lcd43.h"
#include "esp_lv_adapter.h"

static inline lv_display_t *lcd43_start_lvgl(esp_lcd_panel_handle_t *out_panel)
{
    esp_lv_adapter_config_t adapter = ESP_LV_ADAPTER_DEFAULT_CONFIG();
    esp_lcd_panel_handle_t panel;
    esp_lcd_panel_io_handle_t io;
    esp_lcd_touch_handle_t touch;
    if (esp_lv_adapter_init(&adapter) != ESP_OK || lcd43_panel_init(&panel, &io) != ESP_OK) {
        return NULL;
    }
    esp_lv_adapter_display_config_t cfg = {};
    cfg.panel = panel;
    cfg.panel_io = io;
    cfg.profile.interface = ESP_LV_ADAPTER_PANEL_IF_MIPI_DSI;
    cfg.profile.rotation = ESP_LV_ADAPTER_ROTATE_0;
    cfg.profile.hor_res = LCD43_WIDTH;
    cfg.profile.ver_res = LCD43_HEIGHT;
    cfg.profile.buffer_height = 50;
    cfg.tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_PARTIAL;
    lv_display_t *display = esp_lv_adapter_register_display(&cfg);
    if (!display || lcd43_touch_init(&touch) != ESP_OK) {
        return NULL;
    }
    const esp_lv_adapter_touch_config_t input = ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(display, touch);
    if (!esp_lv_adapter_register_touch(&input) || esp_lv_adapter_start() != ESP_OK) {
        return NULL;
    }
    if (out_panel) {
        *out_panel = panel;
    }
    return display;
}
