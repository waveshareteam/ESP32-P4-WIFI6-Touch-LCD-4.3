# 07_Camera_ISP_Tuning

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过串口调整摄像头曝光和增益。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板、OV5647 摄像头。

## 怎么运行

安装 Arduino-ESP32 3.3.11，将项目文件夹设为 `examples/arduino/`，选择 **ESP32P4 Dev Module**。按[开发板设置](../../README_ZH.md)配置，打开 `07_Camera_ISP_Tuning.ino` 并上传。

## 预期现象

输入 `s` 打印参数，输入 `t 1` 显示测试图案。

## 常见问题

每条命令末尾需加换行符，输入 `t 0` 恢复实时画面。
