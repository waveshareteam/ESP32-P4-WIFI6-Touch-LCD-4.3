# 12_usb_extend_screen

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过 USB 扩展显示并按需启用触摸和音频。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板、USB 数据线和运行兼容发送程序的电脑。

## 怎么运行

请在 ESP-IDF v6.1.1 环境下进入本目录执行。

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## 预期现象

开发板显示主机发送的 JPEG 图像，启用 HID 后会回传触摸数据。

## 常见问题

请使用 USB OTG 接口和兼容的主机发送程序，精简配置关闭 HID 触摸和 UAC 音频。
