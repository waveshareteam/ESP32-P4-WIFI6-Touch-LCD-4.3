# 03_Drawing_board

[English](README.md) | [简体中文](README_ZH.md)

## 功能

使用 GT911 五点触控绘图。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板。

## 怎么运行

安装 Arduino-ESP32 3.3.11，将项目文件夹设为 `examples/arduino/`，选择 **ESP32P4 Dev Module**。按[开发板设置](../../README_ZH.md)配置，打开 `03_Drawing_board.ino` 并上传。

## 预期现象

手指滑动时，各条轨迹上会留下蓝色圆点。

## 常见问题

程序每 20 毫秒轮询触控，初始化失败时会等待。
