# 08_SD_Card

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Test four-bit SDMMC file access.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board and a FAT32 microSD card.

## How to Run

Install Arduino-ESP32 3.3.11, set the sketchbook to `examples/arduino/` and select **ESP32P4 Dev Module**. Apply the [board settings](../../README.md), open `08_SD_Card.ino` and upload.

## Expected Result

The monitor reports capacity, the file readback and the root directory contents.

## Troubleshooting

The test writes `/hello_lcd43.txt` on the card.
