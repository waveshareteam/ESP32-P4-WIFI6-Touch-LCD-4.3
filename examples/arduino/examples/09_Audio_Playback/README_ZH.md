# 09_Audio_Playback

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过 ES8311 播放旋律。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板、扬声器。

## 怎么运行

安装 Arduino-ESP32 3.3.11，将项目文件夹设为 `examples/arduino/`，选择 **ESP32P4 Dev Module**。按[开发板设置](../../README_ZH.md)配置，打开 `09_Audio_Playback.ino` 并上传。

## 预期现象

扬声器循环播放旋律，每轮之间有短暂停顿。

## 常见问题

程序在本地生成音频采样，无需准备音频文件。
