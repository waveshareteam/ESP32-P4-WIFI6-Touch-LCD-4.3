# 11_esp_brookesia_phone

[English](README.md) | [简体中文](README_ZH.md)

## 功能

启动 ESP-Brookesia 手机界面。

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

状态栏时钟更新，可触摸打开随附的 Squareline 应用。

## 常见问题

工程已包含 Brookesia 核心和 Squareline 应用，默认关闭可选的 AI 框架。
