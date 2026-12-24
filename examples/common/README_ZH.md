# ESP32-P4 芯片配置

[English](README.md) | [简体中文](README_ZH.md)

[ESP-IDF 示例](../esp-idf/)默认使用 Rev3.x 和 250 MHz PSRAM。Rev1.3 芯片请安装 `esp-bmgr-assist` 后，在 ESP-IDF v6.1.1 环境中进入示例目录执行以下命令。设置目标芯片会重新生成 `sdkconfig`，请先保存本地修改。

```bash
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;../../common/profiles/rev1_3.defaults" set-target esp32p4 build
```

[Rev1.3 配置](profiles/rev1_3.defaults)使用 200 MHz PSRAM。两个修订版都由 ESP-IDF 选择 MIPI PHY 参考时钟，屏幕使用 30 MHz 像素时钟和两条 500 Mbps 数据通道。普通示例轮询 GT911，不驱动复位线。[出厂应用](../factory/README_ZH.md)使用板卡定义中的 GPIO23 复位和 TDM 音频配置。

[可选配置](profiles/)提供麦克风回环、RGB888 和关闭 HID、UAC 的 USB 模式。USB 示例请使用 `usb_rgb888.defaults` 同步切换解码器和面板。诊断包用法见 [LCD 诊断](../../docs/DIAGNOSTICS_ZH.md)。
