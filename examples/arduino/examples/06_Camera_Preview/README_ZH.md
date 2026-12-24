# 06_Camera_Preview

[English](README.md) | [简体中文](README_ZH.md)

## 功能

显示 OV5647 实时预览。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板、OV5647 摄像头。

## 怎么运行

安装 Arduino-ESP32 3.3.11，将项目文件夹设为 `examples/arduino/`，选择 **ESP32P4 Dev Module**。按[开发板设置](../../README_ZH.md)配置，打开 `06_Camera_Preview.ino` 并上传。

## 预期现象

屏幕显示摄像头采集的 RGB565 画面。

## 常见问题

编译前启用 PSRAM，开机前连接摄像头。
