# 09_video_lcd_display

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Preview an OV5647 camera on the LCD.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board and an OV5647 MIPI-CSI camera.

## How to Run

Run in this directory with ESP-IDF v6.1.1.

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## Expected Result

The PPA converts and center-crops the negotiated frames for the portrait screen without scaling.

## Troubleshooting

The sensor defaults to 800 × 800 RAW8 at 50 fps. Select 800 × 1280 in `menuconfig` to change the field of view.
