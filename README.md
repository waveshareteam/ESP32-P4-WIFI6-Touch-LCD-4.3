<div align="center">
  <h1>ESP32-P4-WIFI6-Touch-LCD-4.3</h1>
  <p><strong>ESP32-P4 development board with Wi-Fi 6 and a 4.3-inch MIPI-DSI touchscreen</strong></p>
  <p><strong>English</strong> | <a href="README_ZH.md">简体中文</a></p>
  <p>
    <a href="https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3/actions/workflows/build.yml"><img alt="Build" src="https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3/actions/workflows/build.yml/badge.svg"></a>
    <a href="https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3/releases/latest"><img alt="Latest Release" src="https://img.shields.io/github/v/release/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3"></a>
    <a href="LICENSE"><img alt="License" src="https://img.shields.io/github/license/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3"></a>
  </p>
  <p>
    <a href="https://www.waveshare.com/esp32-p4-wifi6-touch-lcd-4.3.htm">🛒 Product</a> &middot;
    <a href="https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3/releases/latest">📦 Firmware</a> &middot;
    <a href="examples/esp-idf/">🧩 ESP-IDF</a> &middot;
    <a href="examples/arduino/examples/">🔧 Arduino</a> &middot;
    <a href="https://docs.waveshare.com/ESP32-P4-WIFI6-Touch-LCD-4.3/">📖 Documentation</a>
  </p>
  <p><img src="docs/images/esp32-p4-wifi6-touch-lcd-4.3.jpg" alt="ESP32-P4-WIFI6-Touch-LCD-4.3 development board" width="500"></p>
</div>

---

## ✨ Overview

The ESP32-P4 drives a 480 × 800 touch display and handles camera and audio processing. An ESP32-C6 provides Wi-Fi over SDIO. Start with a single peripheral or try the [Brookesia factory application](examples/factory/).

| Feature | Device / interface |
| --- | --- |
| Processor | ESP32-P4NRW32 |
| Memory | 32 MB Flash / 32 MB PSRAM |
| Wireless | ESP32-C6-MINI-1 · 2.4 GHz Wi-Fi 6 / Bluetooth LE |
| Display | 4.3-inch IPS · ST7701 / MIPI-DSI · 480 × 800 |
| Touch | GT911 / I²C |
| Audio | ES8311 / ES7210 |
| Camera | MIPI-CSI / OV5647 |
| Storage | microSD / SDMMC |
| Board support | ESP Board Manager · `waveshare/waveshare_boards` 0.3.9 |

## 📦 Quick Start

When available, use a ready-to-flash example package from the
[latest release](https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3/releases/latest).

1. Download the `*-combined.zip` package for the example and framework version you need.
2. Extract the archive and install esptool with `python -m pip install esptool`.
3. Connect the board over USB.
4. Run `flash_combined.bat PORT` on Windows or `./flash_combined.sh PORT` on Linux.
5. Reset the board if it does not restart automatically.

Factory firmware (restores the out-of-box demo): download the file whose name contains `FactoryOnly` from the [`firmware`](firmware/) folder.

Choose the recovery image for your chip revision. The Rev1.3 and Rev3.2 images are different.

## 🧪 Examples

### ESP-IDF

| Example | Main feature |
| --- | --- |
| [01_HowToCreateProject](examples/esp-idf/01_HowToCreateProject/) | Start with a minimal ESP-IDF project |
| [02_HelloWorld](examples/esp-idf/02_HelloWorld/) | Print chip and memory information |
| [03_i2c_tools](examples/esp-idf/03_i2c_tools/) | Scan and inspect the I²C bus from a serial console |
| [04_wifistation](examples/esp-idf/04_wifistation/) | Connect to Wi-Fi through the ESP32-C6 over SDIO |
| [05_sdmmc](examples/esp-idf/05_sdmmc/) | Write, rename and read a file on microSD |
| [06_I2SCodec](examples/esp-idf/06_I2SCodec/) | Play PCM audio or loop microphone input to the speaker |
| [07_Displaycolorbar](examples/esp-idf/07_Displaycolorbar/) | Display the MIPI-DSI hardware color bars |
| [08_lvgl_demo_v9](examples/esp-idf/08_lvgl_demo_v9/) | Run the LVGL 9 graphics benchmark |
| [09_video_lcd_display](examples/esp-idf/09_video_lcd_display/) | Preview an OV5647 camera on the LCD |
| [10_mp4_player](examples/esp-idf/10_mp4_player/) | Play MJPEG video from an MP4 or AVI file |
| [11_esp_brookesia_phone](examples/esp-idf/11_esp_brookesia_phone/) | Launch the ESP-Brookesia phone interface |
| [12_usb_extend_screen](examples/esp-idf/12_usb_extend_screen/) | Stream a USB display with optional touch and audio |

### Arduino

| Example | Main feature |
| --- | --- |
| [01_HelloWorld](examples/arduino/examples/01_HelloWorld/) | Draw text and graphics on the LCD |
| [02_AsciiTable](examples/arduino/examples/02_AsciiTable/) | Draw an ASCII character table |
| [03_Drawing_board](examples/arduino/examples/03_Drawing_board/) | Draw with up to five GT911 touch points |
| [04_LVGLV9_Arduino](examples/arduino/examples/04_LVGLV9_Arduino/) | Interact with LVGL 9 widgets |
| [05_GFX_ESPWiFiAnalyzer](examples/arduino/examples/05_GFX_ESPWiFiAnalyzer/) | Plot nearby Wi-Fi networks by channel |
| [06_Camera_Preview](examples/arduino/examples/06_Camera_Preview/) | Show an OV5647 camera preview |
| [07_Camera_ISP_Tuning](examples/arduino/examples/07_Camera_ISP_Tuning/) | Adjust camera exposure and gain over serial |
| [08_SD_Card](examples/arduino/examples/08_SD_Card/) | Test four-bit SDMMC file access |
| [09_Audio_Playback](examples/arduino/examples/09_Audio_Playback/) | Play a melody through the ES8311 |
| [10_Mic_Record](examples/arduino/examples/10_Mic_Record/) | Measure stereo microphone input with the ES7210 |

Libraries used by the sketches are bundled in [`examples/arduino/libraries`](examples/arduino/libraries/).

## 🛠️ Development Environment

| Framework | Version | Examples |
| --- | --- | ---: |
| ESP-IDF | `v6.1.1` | 12 |
| Arduino-ESP32 | `3.3.11` | 10 |

ESP-IDF examples default to Rev3.x with 250 MHz PSRAM. For Rev1.3, see the [200 MHz profile](examples/common/README.md). The [Arduino setup](examples/arduino/) requires Rev3.1 or later and uses 200 MHz PSRAM.

## 📚 Resources

- [Schematic](hardware/schematic/)
- [Product page](https://www.waveshare.com/esp32-p4-wifi6-touch-lcd-4.3.htm)
- [Wiki](https://docs.waveshare.com/ESP32-P4-WIFI6-Touch-LCD-4.3/)

## 🤝 Support

- Example or repository problem: [open an issue](https://github.com/waveshareteam/ESP32-P4-WIFI6-Touch-LCD-4.3/issues/new/choose).
- Product usage, hardware or order questions: [Waveshare support](https://service.waveshare.com/).

## 📄 License

Apache License 2.0. See [LICENSE](LICENSE).
