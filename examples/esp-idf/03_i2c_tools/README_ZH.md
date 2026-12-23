# 03_i2c_tools

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过串口控制台扫描和读写 I²C 总线。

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

在 `i2c-tools>` 后输入 `i2cdetect` 查看应答地址。

## 常见问题

控制台使用 I²C 端口 0，可在扫描前用 `i2cconfig` 调整总线参数。
