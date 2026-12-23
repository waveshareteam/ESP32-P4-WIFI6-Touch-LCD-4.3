# 10_Mic_Record

[English](README.md) | [简体中文](README_ZH.md)

## 功能

使用 ES7210 测量双通道麦克风输入。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板。

## 怎么运行

安装 Arduino-ESP32 3.3.11，将项目文件夹设为 `examples/arduino/`，选择 **ESP32P4 Dev Module**。按[开发板设置](../../README_ZH.md)配置，打开 `10_Mic_Record.ino` 并上传。

## 预期现象

串口显示两路峰值、均方根值以及采样对。

## 常见问题

串口波特率设为 115200，程序不会保存录音文件。
