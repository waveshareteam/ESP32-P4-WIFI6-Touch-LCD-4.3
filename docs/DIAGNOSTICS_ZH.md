# LCD 诊断

[English](DIAGNOSTICS.md) | [简体中文](DIAGNOSTICS_ZH.md)

普通示例和出厂应用使用 [Build](../.github/workflows/build.yml)。独立的 [LCD diagnostics](../.github/workflows/diagnostics.yml) 检查两份恢复镜像的摘要、芯片配置、音频路径、无线日志、USB 选项和随附库。ESP-IDF 构建输入变化时，还会编译备用颜色、回环及精简 USB 配置。

需要完整诊断包时，手动运行 LCD diagnostics 并选择 `all`。在同一分支、同一提交的干净工作树中使用已登录的 GitHub CLI 和 Python 3。

```sh
sh .github/diagnostics/Flash-CI-Firmware.sh list
sh .github/diagnostics/Flash-CI-Firmware.sh preflight --artifact ARTIFACT_NAME
```

Windows 下使用 `.github\diagnostics\Flash-CI-Firmware.cmd -List` 和 `-PreflightOnly -Artifact ARTIFACT_NAME`。工具核对最新运行、提交、完整任务和产物、压缩包路径、偏移及校验和。预检不访问串口。可选的 `flash` 命令每次仅处理一个诊断包，需手动确认，请勿用于[恢复镜像](../firmware/README_ZH.md)。

单独选择 `ai` 可检查示例 11 的实验性 Brookesia AI 配置。其 GMF 依赖要求 ESP-SR 2.0.3，该版本仍引用已移除的 `json` 组件。默认手机界面和出厂语音助手各自使用独立的依赖配置。

播放器需要随附的解封装库，音频编解码组件限制在 2.6 以下，以兼容 Rev3 之前的芯片。USB 音频扩展保留独立的播放和文件接口。普通示例与出厂工程的差异见[芯片配置](../examples/common/README_ZH.md)。
