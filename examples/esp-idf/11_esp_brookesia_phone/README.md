# 11_esp_brookesia_phone

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Launch the ESP-Brookesia phone interface.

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

The clock updates in the status bar and you can open the bundled Squareline app.

## Troubleshooting

The Brookesia core and Squareline app are included. The optional AI framework is off by default.
