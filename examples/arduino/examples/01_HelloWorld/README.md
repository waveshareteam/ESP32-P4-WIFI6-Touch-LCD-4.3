# 01_HelloWorld

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Draw text and graphics on the LCD.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board.

## How to Run

Install Arduino-ESP32 3.3.11, set the sketchbook to `examples/arduino/` and select **ESP32P4 Dev Module**. Apply the [board settings](../../README.md), open `01_HelloWorld.ino` and upload.

## Expected Result

The screen turns red, green and blue in turn before displaying the greeting.

## Troubleshooting

If the console shows `gfx->begin() failed!`, check that the bundled display adapter is installed.
