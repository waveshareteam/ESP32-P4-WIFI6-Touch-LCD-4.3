# 10_mp4_player

[English](README.md) | [简体中文](README_ZH.md)

## 功能

从 MP4 或 AVI 文件播放 MJPEG 视频。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板、microSD 卡和可选扬声器。

## 怎么运行

请在 ESP-IDF v6.1.1 环境下进入本目录执行。 上电前在卡的根目录放入 MJPEG 文件 `test_video.mp4`。

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## 预期现象

屏幕循环播放视频，音频设备打开失败时仍可静音播放。

## 常见问题

视频编码需为 MJPEG，音频可用 AAC 或 MP3，不支持 H.264。其他文件名可在 `menuconfig` 的 `Video File Name` 中设置。
