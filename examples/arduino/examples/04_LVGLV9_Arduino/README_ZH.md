# 04_LVGLV9_Arduino

[English](README.md) | [简体中文](README_ZH.md)

## 功能

操作 LVGL 9 控件。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板。

## 怎么运行

安装 Arduino-ESP32 3.3.11，将项目文件夹设为 `examples/arduino/`，选择 **ESP32P4 Dev Module**。按[开发板设置](../../README_ZH.md)配置，打开 `04_LVGLV9_Arduino.ino` 并上传。

## 预期现象

点击 “Touch me” 增加计数，也可以拖动滑块。

## 常见问题

请使用随附的 `lv_conf.h`，GT911 初始化失败时界面仍会显示，但无法触控。
