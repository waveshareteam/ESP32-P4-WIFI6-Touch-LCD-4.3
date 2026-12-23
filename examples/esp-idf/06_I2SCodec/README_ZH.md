# 06_I2SCodec

[English](README.md) | [简体中文](README_ZH.md)

## 功能

播放 PCM 音频或将麦克风输入回放至扬声器。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板、扬声器。

## 怎么运行

请在 ESP-IDF v6.1.1 环境下进入本目录执行。

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## 预期现象

ES8311 播放内置的 `canon.pcm`，回环模式会将 ES7210 输入送至扬声器。

## 常见问题

测试麦克风时，请在构建前运行 `idf.py menuconfig` 并选择回环模式。
