# 06_Camera_Preview

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Show an OV5647 camera preview.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board and an OV5647 camera.

## How to Run

Install Arduino-ESP32 3.3.11, set the sketchbook to `examples/arduino/` and select **ESP32P4 Dev Module**. Apply the [board settings](../../README.md), open `06_Camera_Preview.ino` and upload.

## Expected Result

RGB565 frames from the camera appear on the display.

## Troubleshooting

Enable PSRAM before compiling and connect the camera before starting the board.
