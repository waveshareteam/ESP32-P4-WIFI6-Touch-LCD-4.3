# 01_HowToCreateProject

[English](README.md) | [简体中文](README_ZH.md)

## 功能

从最小 ESP-IDF 工程开始。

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

启动完成后应用直接返回。

## 常见问题

空的 `app_main` 没有输出，可在 `main/main.c` 中添加代码。
