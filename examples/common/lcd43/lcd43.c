/* SPDX-License-Identifier: Apache-2.0 */
#include "lcd43.h"
#include "esp_check.h"
#include "driver/ledc.h"

static const char *TAG = "lcd43";

// Apply the examples' bus settings before the first device acquires the bus.
// The factory application uses the unmodified board defaults.
static esp_err_t prepare_i2c(void)
{
    static bool prepared;
    if (prepared) {
        return ESP_OK;
    }
    const char *name = ESP_BOARD_PERIPH_NAME_I2C_MASTER;
    i2c_master_bus_config_t *base;
    ESP_RETURN_ON_ERROR(esp_board_manager_prepare(), TAG, "Prepare board");
    ESP_RETURN_ON_ERROR(esp_board_periph_get_config(name, (void **)&base), TAG, "I2C config");
    i2c_master_bus_config_t cfg = *base;
    cfg.glitch_ignore_cnt = 0;
    cfg.intr_priority = 0;
    cfg.flags.enable_internal_pullup = false;
    ESP_RETURN_ON_ERROR(esp_board_periph_override_config(name, &cfg, sizeof(cfg)), TAG, "I2C override");
    prepared = true;
    return ESP_OK;
}

#ifdef CONFIG_ESP_BOARD_DEV_DISPLAY_LCD_SUPPORT
esp_err_t lcd43_panel_init(esp_lcd_panel_handle_t *panel, esp_lcd_panel_io_handle_t *io)
{
    const char *name = ESP_BOARD_DEVICE_NAME_DISPLAY_LCD;
    dev_display_lcd_config_t *base;
    dev_display_lcd_handles_t *handles;
    ESP_RETURN_ON_ERROR(esp_board_manager_prepare(), TAG, "Prepare board");
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_config(name, (void **)&base), TAG, "LCD config");
    ESP_RETURN_ON_FALSE(base->lcd_width == LCD43_WIDTH && base->lcd_height == LCD43_HEIGHT,
                        ESP_ERR_INVALID_SIZE, TAG, "Unexpected panel size");
    dev_display_lcd_config_t cfg = *base;
    cfg.sub_cfg.dsi.dpi_config.num_fbs = CONFIG_LCD43_DPI_BUFFER_NUMS;
    cfg.sub_cfg.dsi.use_dma2d = false;
#if CONFIG_LCD43_RGB888
    cfg.bits_per_pixel = 24;
    cfg.frame_format = DEV_DISPLAY_LCD_FRAME_FORMAT_RGB888;
    cfg.sub_cfg.dsi.dpi_config.in_color_format = LCD_COLOR_FMT_RGB888;
    cfg.sub_cfg.dsi.dpi_config.out_color_format = LCD_COLOR_FMT_RGB888;
#endif
    ESP_RETURN_ON_ERROR(esp_board_device_override_config(name, &cfg, sizeof(cfg)), TAG, "Panel format");
    ESP_RETURN_ON_ERROR(esp_board_manager_init_device_by_name(ESP_BOARD_DEVICE_NAME_LCD_BRIGHTNESS), TAG, "LEDC");
    ESP_RETURN_ON_ERROR(esp_board_manager_init_device_by_name(name), TAG, "Panel init");
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_handle(name, (void **)&handles), TAG, "LCD handles");
    *panel = handles->panel_handle;
    if (io) {
        *io = handles->io_handle;
    }
    return ESP_OK;
}

esp_err_t lcd43_backlight_on(void)
{
    const char *name = ESP_BOARD_DEVICE_NAME_LCD_BRIGHTNESS;
    periph_ledc_handle_t *handle;
    dev_ledc_ctrl_config_t *ctrl;
    periph_ledc_config_t *cfg;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_handle(name, (void **)&handle), TAG, "Backlight");
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_config(name, (void **)&ctrl), TAG, "Brightness");
    ESP_RETURN_ON_ERROR(esp_board_periph_get_config(ctrl->ledc_name, (void **)&cfg), TAG, "LEDC");
    uint32_t duty = (1U << cfg->duty_resolution) - 1;
    ESP_RETURN_ON_ERROR(ledc_set_duty(handle->speed_mode, handle->channel, duty), TAG, "Duty");
    return ledc_update_duty(handle->speed_mode, handle->channel);
}

// The generic touch device probes for 200 ms. The examples use 100 ms per
// candidate and leave both strap pins floating. Keep the driver's board hook.
extern esp_err_t lcd_touch_factory_entry_t(esp_lcd_panel_io_handle_t io,
                                           const esp_lcd_touch_config_t *config,
                                           esp_lcd_touch_handle_t *touch);

static int touch_open(void *config, int size, void **result)
{
    const dev_lcd_touch_config_t *cfg = config;
    if (!cfg || size != sizeof(*cfg) || !result) {
        return ESP_ERR_INVALID_ARG;
    }
    const dev_lcd_touch_i2c_sub_config_t *i2c = &cfg->sub_cfg.i2c;
    void *bus = NULL;
    ESP_RETURN_ON_ERROR(esp_board_periph_ref_handle(i2c->i2c_name, &bus), TAG, "Touch bus");
    static dev_lcd_touch_handles_t handles;
    esp_lcd_panel_io_i2c_config_t io = i2c->io_i2c_config;
    esp_err_t err = ESP_ERR_NOT_FOUND;
    for (size_t i = 0; i < i2c->i2c_addr_count; ++i) {
        io.dev_addr = i2c->i2c_addr[i] >> 1;
        if (i2c_master_probe(bus, io.dev_addr, 100) != ESP_OK) {
            continue;
        }
        err = esp_lcd_new_panel_io_i2c(bus, &io, &handles.io_handle);
        if (err == ESP_OK) {
            err = lcd_touch_factory_entry_t(handles.io_handle, &cfg->touch_config, &handles.touch_handle);
            if (err == ESP_OK) {
                *result = &handles;
                return ESP_OK;
            }
            esp_lcd_panel_io_del(handles.io_handle);
        }
        break;
    }
    esp_board_periph_unref_handle(i2c->i2c_name);
    return err;
}

static int touch_close(void *handle)
{
    dev_lcd_touch_handles_t *handles = handle;
    ESP_RETURN_ON_ERROR(esp_lcd_touch_del(handles->touch_handle), TAG, "Touch release");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_del(handles->io_handle), TAG, "Touch IO release");
    return esp_board_periph_unref_handle(ESP_BOARD_PERIPH_NAME_I2C_MASTER);
}

esp_err_t lcd43_touch_init(esp_lcd_touch_handle_t *touch)
{
    const char *name = ESP_BOARD_DEVICE_NAME_LCD_TOUCH;
    dev_lcd_touch_config_t *base;
    dev_lcd_touch_handles_t *handles;
    ESP_RETURN_ON_ERROR(prepare_i2c(), TAG, "Touch bus");
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_config(name, (void **)&base), TAG, "Touch config");
    dev_lcd_touch_config_t cfg = *base;
    // Preserve polling and the strap-selected address without toggling GPIO23.
    cfg.touch_config.rst_gpio_num = GPIO_NUM_NC;
    ESP_RETURN_ON_ERROR(esp_board_device_override_config(name, &cfg, sizeof(cfg)), TAG, "Touch reset");
    ESP_RETURN_ON_ERROR(esp_board_device_set_ops(name, touch_open, touch_close), TAG, "Touch probe");
    ESP_RETURN_ON_ERROR(esp_board_manager_init_device_by_name(name), TAG, "GT911");
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_handle(name, (void **)&handles), TAG, "GT911 handle");
    *touch = handles->touch_handle;
    return ESP_OK;
}

#endif

// The media examples use Philips I2S. Keep the factory TDM layout separate.
static esp_err_t prepare_audio(void)
{
    static bool prepared;
    if (prepared) {
        return ESP_OK;
    }
    ESP_RETURN_ON_ERROR(prepare_i2c(), TAG, "Codec bus");
    const char *names[] = {ESP_BOARD_PERIPH_NAME_I2S_AUDIO_OUT, ESP_BOARD_PERIPH_NAME_I2S_AUDIO_IN};
    for (size_t i = 0; i < 2; ++i) {
        periph_i2s_config_t *base;
        ESP_RETURN_ON_ERROR(esp_board_periph_get_config(names[i], (void **)&base), TAG, "I2S config");
        const i2s_tdm_gpio_config_t pins = base->i2s_cfg.tdm.gpio_cfg;
        periph_i2s_config_t cfg = *base;
        cfg.mode = I2S_COMM_MODE_STD;
#ifdef CONFIG_USB_AUDIO_I2S_PORT
        cfg.port = CONFIG_USB_AUDIO_I2S_PORT;
#endif
        cfg.i2s_cfg.std = (i2s_std_config_t) {
            .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(22050),
            .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
            .gpio_cfg = {.mclk = pins.mclk, .bclk = pins.bclk, .ws = pins.ws, .dout = pins.dout, .din = pins.din},
        };
        ESP_RETURN_ON_ERROR(esp_board_periph_override_config(names[i], &cfg, sizeof(cfg)), TAG, "I2S mode");
    }
    prepared = true;
    return ESP_OK;
}

esp_codec_dev_handle_t lcd43_codec_init(const char *device)
{
    dev_audio_codec_config_t *base;
    dev_audio_codec_handles_t *handles;
    if (prepare_audio() != ESP_OK ||
        esp_board_manager_get_device_config(device, (void **)&base) != ESP_OK) {
        return NULL;
    }
    dev_audio_codec_config_t cfg = *base;
    cfg.i2c_cfg.frequency = 100000;
#ifdef CONFIG_USB_AUDIO_I2S_PORT
    cfg.i2s_cfg.port = CONFIG_USB_AUDIO_I2S_PORT;
#endif
    if (cfg.dac_enabled) {
        cfg.codec_pa_cfg.hw_gain.pa_voltage = 5.0f;
        cfg.codec_pa_cfg.hw_gain.codec_dac_voltage = 3.3f;
    } else {
        // Use the codec's default input pair, without the factory AEC reference.
        cfg.codec_adc_cfg.label = "";
    }
    if (esp_board_device_override_config(device, &cfg, sizeof(cfg)) != ESP_OK ||
        esp_board_manager_init_device_by_name(device) != ESP_OK ||
        esp_board_manager_get_device_handle(device, (void **)&handles) != ESP_OK) {
        return NULL;
    }
    return handles->codec_dev;
}


#ifdef CONFIG_ESP_BOARD_DEV_FS_FAT_SUPPORT
esp_err_t lcd43_mount_sd(void)
{
    dev_fs_fat_config_t *base;
    const char *name = ESP_BOARD_DEVICE_NAME_FS_SDCARD;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_config(name, (void **)&base), TAG, "SD config");
    dev_fs_fat_config_t cfg = *base;
    cfg.vfs_config.allocation_unit_size = 64 * 1024;
    cfg.sub_cfg.sdmmc.slot_flags = 0;
    // Mount slot 0 with its own LDO, without switching the factory power GPIO.
    static void *card;
    return dev_fs_fat_init(&cfg, sizeof(cfg), &card);
}
#endif
