# 03_i2c_tools

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Scan and inspect the I²C bus from a serial console.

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

Enter `i2cdetect` at the `i2c-tools>` prompt to see responding addresses.

## Troubleshooting

This console owns I²C port 0. Use `i2cconfig` to change the bus settings before scanning.
