# 12_usb_extend_screen

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Stream a USB display with optional touch and audio.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board and a USB data cable and a computer running a compatible sender.

## How to Run

Run in this directory with ESP-IDF v6.1.1.

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## Expected Result

The board displays JPEG frames from the host and sends touch reports over HID when enabled.

## Troubleshooting

Use the USB OTG port and a compatible host sender. The minimal profile disables HID touch and UAC audio.
