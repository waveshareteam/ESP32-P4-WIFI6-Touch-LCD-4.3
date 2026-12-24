# Arduino 设置

[English](README.md) | [简体中文](README_ZH.md)

安装 Arduino-ESP32 3.3.11，将项目文件夹设为 `examples/arduino/`，打开[草图](examples/)并选择 **ESP32P4 Dev Module**。菜单标注从 v3.00 开始，但预编译核心实际要求芯片为 Rev3.1 或更高版本。

| 工具菜单 | 取值 |
| --- | --- |
| Chip Variant | v3.00 or newer（`postv3`） |
| PSRAM | Enabled |
| Flash Size | 32 MB |
| Flash Mode / Frequency | QIO / 80 MHz |
| Partition Scheme | 32 MB Flash，13 MB 应用 / 7 MB 数据 |

请配套使用随附的 GFX 1.6.0、LVGL 9.3.0、`lv_conf.h` 和 [board_config](libraries/board_config/)。Arduino 原生驱动通过[参数映射](libraries/board_config/pin_config.h)使用 waveshare_boards 0.3.9 的本型号定义，保留 I²S 端口 0，在 0x5D 或 0x14 轮询 GT911，不驱动 INT 和 RST。Arduino 无需运行选板命令。

使用 Arduino CLI 时，从仓库根目录编译，采用 [product.json](../../.github/product.json) 中的 FQBN，并加上 `--libraries examples/arduino/libraries`。
