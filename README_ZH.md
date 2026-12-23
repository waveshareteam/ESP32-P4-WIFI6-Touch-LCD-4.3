<div align="center">
  <h1>ESP32-P4-WIFI6-Touch-LCD-4.3</h1>
  <p><strong>搭载 Wi-Fi 6 和 4.3 英寸 MIPI-DSI 触摸屏的 ESP32-P4 开发板</strong></p>
  <p><a href="README.md">English</a> | <strong>简体中文</strong></p>
  <p>
    <a href="https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3/actions/workflows/build.yml"><img alt="构建" src="https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3/actions/workflows/build.yml/badge.svg"></a>
    <a href="https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3/releases/latest"><img alt="最新版本" src="https://img.shields.io/github/v/release/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3"></a>
    <a href="LICENSE"><img alt="许可证" src="https://img.shields.io/github/license/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3"></a>
  </p>
  <p>
    <a href="https://www.waveshare.com/esp32-p4-wifi6-touch-lcd-4.3.htm">🛒 产品</a> &middot;
    <a href="https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3/releases/latest">📦 固件</a> &middot;
    <a href="examples/esp-idf/">🧩 ESP-IDF</a> &middot;
    <a href="examples/arduino/examples/">🔧 Arduino</a> &middot;
    <a href="https://docs.waveshare.net/ESP32-P4-WIFI6-Touch-LCD-4.3/">📖 文档</a>
  </p>
  <p><img src="docs/images/esp32-p4-wifi6-touch-lcd-4.3.jpg" alt="ESP32-P4-WIFI6-Touch-LCD-4.3 开发板" width="500"></p>
</div>

---

## ✨ 概述

ESP32-P4 驱动 480 × 800 触摸屏并处理图像与音频，ESP32-C6 通过 SDIO 提供 Wi-Fi。可从单项外设示例入手，也可体验 [Brookesia 出厂应用](examples/factory/README_ZH.md)。

| 功能 | 器件或接口 |
| --- | --- |
| 处理器 | ESP32-P4NRW32 |
| 存储器 | 32 MB Flash / 32 MB PSRAM |
| 无线 | ESP32-C6-MINI-1 · 2.4 GHz Wi-Fi 6 / Bluetooth LE |
| 显示 | 4.3 英寸 IPS · ST7701 / MIPI-DSI · 480 × 800 |
| 触摸 | GT911 / I²C |
| 音频 | ES8311 / ES7210 |
| 摄像头 | MIPI-CSI / OV5647 |
| 存储扩展 | microSD / SDMMC |
| 板级支持 | ESP Board Manager · `waveshare/waveshare_boards` 0.3.9 |

## 📦 快速开始

如已发布示例包，可使用[最新版本](https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3/releases/latest)中打包好的可烧录固件。

1. 下载所需示例和框架版本对应的 `*-combined.zip`。
2. 解压后通过 `python -m pip install esptool` 安装 esptool。
3. 通过 USB 连接开发板。
4. Windows 运行 `flash_combined.bat PORT`，Linux 运行 `./flash_combined.sh PORT`。
5. 如果开发板未自动重启，请手动复位。

出厂固件（恢复开箱演示）：在 [`firmware`](firmware/) 目录下载文件名带 `FactoryOnly` 的文件。

请按芯片修订版选择恢复镜像，Rev1.3 和 Rev3.2 使用不同文件。

## 🧪 示例

### ESP-IDF

| 示例 | 主要功能 |
| --- | --- |
| [01_HowToCreateProject](examples/esp-idf/01_HowToCreateProject/README_ZH.md) | 从最小 ESP-IDF 工程开始 |
| [02_HelloWorld](examples/esp-idf/02_HelloWorld/README_ZH.md) | 打印芯片及内存信息 |
| [03_i2c_tools](examples/esp-idf/03_i2c_tools/README_ZH.md) | 通过串口控制台扫描和读写 I²C 总线 |
| [04_wifistation](examples/esp-idf/04_wifistation/README_ZH.md) | 通过 SDIO 连接 ESP32-C6 并接入无线网络 |
| [05_sdmmc](examples/esp-idf/05_sdmmc/README_ZH.md) | 在 microSD 卡上写入、重命名并读回文件 |
| [06_I2SCodec](examples/esp-idf/06_I2SCodec/README_ZH.md) | 播放 PCM 音频或将麦克风输入回放至扬声器 |
| [07_Displaycolorbar](examples/esp-idf/07_Displaycolorbar/README_ZH.md) | 显示 MIPI-DSI 硬件彩条 |
| [08_lvgl_demo_v9](examples/esp-idf/08_lvgl_demo_v9/README_ZH.md) | 运行 LVGL 9 图形性能测试 |
| [09_video_lcd_display](examples/esp-idf/09_video_lcd_display/README_ZH.md) | 在屏幕上预览 OV5647 摄像头画面 |
| [10_mp4_player](examples/esp-idf/10_mp4_player/README_ZH.md) | 从 MP4 或 AVI 文件播放 MJPEG 视频 |
| [11_esp_brookesia_phone](examples/esp-idf/11_esp_brookesia_phone/README_ZH.md) | 启动 ESP-Brookesia 手机界面 |
| [12_usb_extend_screen](examples/esp-idf/12_usb_extend_screen/README_ZH.md) | 通过 USB 扩展显示并按需启用触摸和音频 |

### Arduino

| 示例 | 主要功能 |
| --- | --- |
| [01_HelloWorld](examples/arduino/examples/01_HelloWorld/README_ZH.md) | 在屏幕上绘制文字和图形 |
| [02_AsciiTable](examples/arduino/examples/02_AsciiTable/README_ZH.md) | 绘制 ASCII 字符表 |
| [03_Drawing_board](examples/arduino/examples/03_Drawing_board/README_ZH.md) | 使用 GT911 五点触控绘图 |
| [04_LVGLV9_Arduino](examples/arduino/examples/04_LVGLV9_Arduino/README_ZH.md) | 操作 LVGL 9 控件 |
| [05_GFX_ESPWiFiAnalyzer](examples/arduino/examples/05_GFX_ESPWiFiAnalyzer/README_ZH.md) | 按信道绘制附近的无线网络 |
| [06_Camera_Preview](examples/arduino/examples/06_Camera_Preview/README_ZH.md) | 显示 OV5647 实时预览 |
| [07_Camera_ISP_Tuning](examples/arduino/examples/07_Camera_ISP_Tuning/README_ZH.md) | 通过串口调整摄像头曝光和增益 |
| [08_SD_Card](examples/arduino/examples/08_SD_Card/README_ZH.md) | 测试四线 SDMMC 文件读写 |
| [09_Audio_Playback](examples/arduino/examples/09_Audio_Playback/README_ZH.md) | 通过 ES8311 播放旋律 |
| [10_Mic_Record](examples/arduino/examples/10_Mic_Record/README_ZH.md) | 使用 ES7210 测量双通道麦克风输入 |

草图使用的库随仓库提供，位于 [`examples/arduino/libraries`](examples/arduino/libraries/)。

## 🛠️ 开发环境

| 开发框架 | 版本 | 示例数 |
| --- | --- | ---: |
| ESP-IDF | `v6.1.1` | 12 |
| Arduino-ESP32 | `3.3.11` | 10 |

ESP-IDF 示例默认面向 Rev3.x，PSRAM 为 250 MHz。Rev1.3 请使用 [200 MHz 配置](examples/common/README_ZH.md)。[Arduino 环境](examples/arduino/README_ZH.md) 要求 Rev3.1 或更高版本，PSRAM 为 200 MHz。

## 📚 资料

- [原理图](hardware/schematic/)
- [产品页](https://www.waveshare.com/esp32-p4-wifi6-touch-lcd-4.3.htm)
- [Wiki](https://docs.waveshare.net/ESP32-P4-WIFI6-Touch-LCD-4.3/)

## 🤝 支持

- 产品使用、硬件或订单问题：[微雪技术支持](https://docs.waveshare.net/ESP32-P4-WIFI6-Touch-LCD-4.3/Technical-Support/)。

## 📄 许可证

Apache License 2.0，详见 [LICENSE](LICENSE)。
