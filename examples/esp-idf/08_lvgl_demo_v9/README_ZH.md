# 08_lvgl_demo_v9

[English](README.md) | [简体中文](README_ZH.md)

## 功能

运行 LVGL 9 图形性能测试。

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

屏幕依次显示绘制和动画测试。

## 常见问题

默认调用 `lv_demo_benchmark()`，音乐和控件演示的调用已注释。
