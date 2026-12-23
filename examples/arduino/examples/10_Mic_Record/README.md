# 10_Mic_Record

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Measure stereo microphone input with the ES7210.

## Hardware Required

ESP32-P4-WIFI6-Touch-LCD-4.3 development board.

## How to Run

Install Arduino-ESP32 3.3.11, set the sketchbook to `examples/arduino/` and select **ESP32P4 Dev Module**. Apply the [board settings](../../README.md), open `10_Mic_Record.ino` and upload.

## Expected Result

The serial monitor prints peak and RMS values for both channels and sample pairs.

## Troubleshooting

Read the output at 115200 baud. The sketch does not save a recording.
