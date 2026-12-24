# 01_HelloWorld

[English](README.md) | [简体中文](README_ZH.md)

## 功能

在屏幕上绘制文字和图形。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板。

## 怎么运行

安装 Arduino-ESP32 3.3.11，将项目文件夹设为 `examples/arduino/`，选择 **ESP32P4 Dev Module**。按[开发板设置](../../README_ZH.md)配置，打开 `01_HelloWorld.ino` 并上传。

## 预期现象

屏幕依次显示红、绿、蓝三色，随后出现问候文字。

## 常见问题

串口提示 `gfx->begin() failed!` 时，检查是否安装了随附的显示适配库。
