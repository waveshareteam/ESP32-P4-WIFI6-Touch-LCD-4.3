# Brookesia 出厂应用

[English](README.md) | [简体中文](README_ZH.md)

## 功能

提供触控桌面、媒体应用、系统设置和小智语音助手。媒体格式及激活步骤见[应用和分区指南](APPLICATIONS_ZH.md)。

## 硬件需求

默认配置适用于 ESP32-P4 芯片 Rev3.1 或更高版本的 ESP32-P4-WIFI6-Touch-LCD-4.3。摄像、声音输出和视频播放分别需要 OV5647、扬声器和 microSD 卡。

## 怎么运行

请在 ESP-IDF v6.1.1 环境中进入本目录执行。

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## 预期现象

桌面加载内置应用。可在 Settings 中连接 Wi-Fi，用 MusicPlayer 播放内置曲目，或用 VideoPlayer 播放 `/sdcard/avi` 下的 MJPEG/PCM 文件。

## 常见问题

修改分区表、语音模型或 SPIFFS 内容后需完整烧录。仅更新应用不会写入模型和媒体分区。
