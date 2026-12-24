#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_memory_utils.h"
#include "lvgl.h"
#include "lcd43_lvgl.h"
#include "lv_demos.h"

void app_main(void)
{
    ESP_ERROR_CHECK(lcd43_start_lvgl(NULL) ? ESP_OK : ESP_FAIL);
    lcd43_backlight_on();

    esp_lv_adapter_lock(-1);

    // lv_demo_music();
    lv_demo_benchmark();
    // lv_demo_widgets();

    esp_lv_adapter_unlock();
}
