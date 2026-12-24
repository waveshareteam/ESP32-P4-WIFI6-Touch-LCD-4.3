# 10_mp4_player

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Play MJPEG video from an MP4 or AVI file.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board and a microSD card and an optional speaker.

## How to Run

Run in this directory with ESP-IDF v6.1.1. Put an MJPEG file named `test_video.mp4` in the card root before powering on.

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## Expected Result

Video loops on the LCD. Playback continues without sound if the codec fails to open.

## Troubleshooting

Use MJPEG video with AAC or MP3 audio. To open another file, change `Video File Name` in `menuconfig`.
