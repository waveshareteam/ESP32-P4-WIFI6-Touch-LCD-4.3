# 04_wifistation

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Connect to Wi-Fi through the ESP32-C6 over SDIO.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board and a 2.4 GHz access point.

## How to Run

Run in this directory with ESP-IDF v6.1.1. Set the SSID and password under **Example Configuration** when the menu opens.

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py menuconfig
idf.py build flash monitor
```

## Expected Result

The serial log reports the assigned IP address or a connection failure.

## Troubleshooting

Use a 2.4 GHz network and compatible ESP-Hosted firmware on the ESP32-C6. The default credentials are placeholders.
