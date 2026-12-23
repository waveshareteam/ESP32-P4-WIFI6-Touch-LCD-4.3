# 08_SD_Card

[English](README.md) | [简体中文](README_ZH.md)

## 功能

测试四线 SDMMC 文件读写。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板、FAT32 格式的 microSD 卡。

## 怎么运行

安装 Arduino-ESP32 3.3.11，将项目文件夹设为 `examples/arduino/`，选择 **ESP32P4 Dev Module**。按[开发板设置](../../README_ZH.md)配置，打开 `08_SD_Card.ino` 并上传。

## 预期现象

串口显示容量、读回的文件内容和根目录列表。

## 常见问题

测试会在卡中写入 `/hello_lcd43.txt`。
