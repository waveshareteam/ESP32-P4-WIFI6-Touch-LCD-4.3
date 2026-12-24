# 04_LVGLV9_Arduino

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Interact with LVGL 9 widgets.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board.

## How to Run

Install Arduino-ESP32 3.3.11, set the sketchbook to `examples/arduino/` and select **ESP32P4 Dev Module**. Apply the [board settings](../../README.md), open `04_LVGLV9_Arduino.ino` and upload.

## Expected Result

Tap “Touch me” to increment the counter or drag the slider.

## Troubleshooting

Use the bundled `lv_conf.h`. If GT911 initialization fails the screen still renders but ignores touches.
