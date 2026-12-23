# 05_GFX_ESPWiFiAnalyzer

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Plot nearby Wi-Fi networks by channel.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board.

## How to Run

Install Arduino-ESP32 3.3.11, set the sketchbook to `examples/arduino/` and select **ESP32P4 Dev Module**. Apply the [board settings](../../README.md), open `05_GFX_ESPWiFiAnalyzer.ino` and upload.

## Expected Result

The display shows scanned networks and their signal levels.

## Troubleshooting

Scanning uses the onboard ESP32-C6 and requires no network password.
