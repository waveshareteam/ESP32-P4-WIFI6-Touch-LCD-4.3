# Arduino setup

[English](README.md) | [简体中文](README_ZH.md)

Install Arduino-ESP32 3.3.11 and set the sketchbook location to `examples/arduino/`. Open a [sketch](examples/) and choose **ESP32P4 Dev Module**. The prebuilt core requires Rev3.1 or later, even though the menu label starts at v3.00.

| Tools | Value |
| --- | --- |
| Chip Variant | v3.00 or newer (`postv3`) |
| PSRAM | Enabled |
| Flash Size | 32 MB |
| Flash Mode / Frequency | QIO / 80 MHz |
| Partition Scheme | 32 MB Flash, 13 MB application / 7 MB data |

Use the bundled GFX 1.6.0, LVGL 9.3.0, `lv_conf.h` and [board_config](libraries/board_config/) together. The native Arduino drivers use [a mapping](libraries/board_config/pin_config.h) from the LCD-4.3 definition in waveshare_boards 0.3.9. They retain I²S port 0 and poll GT911 at 0x5D or 0x14 without driving INT or RST. There is no Board Manager generation step for Arduino.

For Arduino CLI, use the FQBN in [product.json](../../.github/product.json) with `--libraries examples/arduino/libraries` from the repository root.
