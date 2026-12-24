# 08_lvgl_demo_v9

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Run the LVGL 9 graphics benchmark.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board.

## How to Run

Run in this directory with ESP-IDF v6.1.1.

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## Expected Result

The benchmark cycles through drawing and animation tests.

## Troubleshooting

The default call is `lv_demo_benchmark()`. The music and widgets calls are commented out.
