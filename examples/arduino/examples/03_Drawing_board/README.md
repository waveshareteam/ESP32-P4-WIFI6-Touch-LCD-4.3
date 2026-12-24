# 03_Drawing_board

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Draw with up to five GT911 touch points.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board.

## How to Run

Install Arduino-ESP32 3.3.11, set the sketchbook to `examples/arduino/` and select **ESP32P4 Dev Module**. Apply the [board settings](../../README.md), open `03_Drawing_board.ino` and upload.

## Expected Result

Dragging fingers across the screen leaves blue dots along each path.

## Troubleshooting

The controller is polled every 20 ms and the sketch waits if touch initialization fails.
