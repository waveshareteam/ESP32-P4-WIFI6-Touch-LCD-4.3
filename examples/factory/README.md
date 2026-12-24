# Brookesia factory application

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Run the touch launcher, media apps, settings and Xiaozhi voice assistant. See the [application and partition guide](APPLICATIONS.md) for media formats and activation.

## Hardware Required

Use an ESP32-P4-WIFI6-Touch-LCD-4.3 with Rev3.1 or newer silicon for the default profile. Camera, audio output and video playback require an OV5647, a speaker and a microSD card respectively.

## How to Run

In an ESP-IDF v6.1.1 terminal, run these commands from this directory.

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## Expected Result

The launcher installs the bundled apps. Open Settings to connect to Wi-Fi, MusicPlayer for the included tracks or VideoPlayer for MJPEG/PCM files in `/sdcard/avi`.

## Troubleshooting

Use a full flash after changing the partition table, speech model or SPIFFS content. An application-only update leaves the model and media partitions unchanged.
