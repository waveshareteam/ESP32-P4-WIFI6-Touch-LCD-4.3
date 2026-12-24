# 04_wifistation

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过 SDIO 连接 ESP32-C6 并接入无线网络。

## 硬件需求

ESP32-P4-WIFI6-Touch-LCD-4.3 开发板、2.4 GHz 无线接入点。

## 怎么运行

请在 ESP-IDF v6.1.1 环境下进入本目录执行。 菜单打开后在 **Example Configuration** 中填写网络名和密码。

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py set-target esp32p4
idf.py menuconfig
idf.py build flash monitor
```

## 预期现象

串口显示分配到的 IP 地址或连接失败信息。

## 常见问题

请使用 2.4 GHz 网络并确保 ESP32-C6 运行兼容的 ESP-Hosted 固件，默认网络名和密码为占位值。
