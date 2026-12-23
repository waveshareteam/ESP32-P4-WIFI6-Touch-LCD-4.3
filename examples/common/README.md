# ESP32-P4 profiles

[English](README.md) | [简体中文](README_ZH.md)

The [ESP-IDF examples](../esp-idf/) default to Rev3.x with 250 MHz PSRAM. For a Rev1.3 chip, run the following commands inside the example with ESP-IDF v6.1.1 and `esp-bmgr-assist` installed. Save any local configuration changes first because setting the target regenerates `sdkconfig`.

```bash
idf.py bmgr -b esp32_p4_wifi6_touch_lcd_4_3
idf.py -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;../../common/profiles/rev1_3.defaults" set-target esp32p4 build
```

The [Rev1.3 profile](profiles/rev1_3.defaults) selects 200 MHz PSRAM. Both revisions use the IDF-selected MIPI PHY reference. The panel runs at 30 MHz with two 500 Mbps lanes. The examples poll GT911 without driving its reset line. The [factory application](../factory/) uses the board definition's GPIO23 reset and TDM audio settings.

The optional [profiles](profiles/) exercise microphone echo, RGB888 and USB without HID or UAC. Use `usb_rgb888.defaults` for the USB example to switch both the decoder and panel. For diagnostic packages, see [LCD diagnostics](../../docs/DIAGNOSTICS.md).
