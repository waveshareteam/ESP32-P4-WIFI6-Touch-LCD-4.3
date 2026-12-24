# 06_I2SCodec

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Play PCM audio or loop microphone input to the speaker.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board and a speaker.

## How to Run

Run in this directory with ESP-IDF v6.1.1.

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## Expected Result

The ES8311 plays the bundled `canon.pcm`. Echo mode routes ES7210 input to the speaker.

## Troubleshooting

To test the microphones, select echo mode in `idf.py menuconfig` before building.
