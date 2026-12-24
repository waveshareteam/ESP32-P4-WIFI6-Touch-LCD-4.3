# 02_HelloWorld

[English](README.md) | [简体中文](README_ZH.md)

## 功能

打印芯片及内存信息。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板。

## 怎么运行

请在 ESP-IDF v6.1.1 环境下进入本目录执行。

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## 预期现象

串口打印 Hello world!、芯片修订版、Flash 容量和空闲堆大小，随后显示重启倒计时。

## 常见问题

每次倒计时结束都会调用 `esp_restart()` 重启。
