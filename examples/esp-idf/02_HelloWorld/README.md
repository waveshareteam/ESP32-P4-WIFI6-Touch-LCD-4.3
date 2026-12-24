# 02_HelloWorld

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Print chip and memory information.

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

The monitor shows “Hello world!”, the chip revision, flash size and free heap, followed by a restart countdown.

## Troubleshooting

The example calls `esp_restart()` after each countdown.
