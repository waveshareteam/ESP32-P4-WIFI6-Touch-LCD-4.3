# 09_video_lcd_display

[English](README.md) | [简体中文](README_ZH.md)

## 功能

在屏幕上预览 OV5647 摄像头画面。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板、OV5647 MIPI-CSI 摄像头。

## 怎么运行

请在 ESP-IDF v6.1.1 环境下进入本目录执行。

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## 预期现象

PPA 转换协商得到的图像帧，居中裁剪至竖屏尺寸，不进行缩放。

## 常见问题

传感器默认输出 800 × 800 RAW8、50 帧每秒，可在 `menuconfig` 中选择 800 × 1280 调整视野。
