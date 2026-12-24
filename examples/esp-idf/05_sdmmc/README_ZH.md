# 05_sdmmc

[English](README.md) | [简体中文](README_ZH.md)

## 功能

在 microSD 卡上写入、重命名并读回文件。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板、FAT 格式的 microSD 卡。

## 怎么运行

请在 ESP-IDF v6.1.1 环境下进入本目录执行。

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py build flash monitor
```

## 预期现象

串口显示卡信息、读回的内容及卸载结果。

## 常见问题

请用备用卡，测试会写入 `hello.txt` 并替换已有的 `foo.txt`。
