# LCD 诊断

[English](DIAGNOSTICS.md) | [简体中文](DIAGNOSTICS_ZH.md)

普通示例和出厂应用使用 [Build](../.github/workflows/build.yml)。独立的 [LCD diagnostics](../.github/workflows/diagnostics.yml) 检查两份恢复镜像的摘要、芯片配置、音频路径、无线日志、USB 选项和随附库。ESP-IDF 构建输入变化时，还会编译备用颜色、回环及精简 USB 配置。

选择 `variants` 可单独构建 7 个备用配置，包含麦克风回环、5 个 RGB888 配置和 USB 精简模式。选择 `all` 还会构建 11 个默认配置，共生成 18 个诊断包。

在同一分支、同一提交的干净工作树中使用已登录的 GitHub CLI 和 Python 3。

```sh
sh .github/diagnostics/Flash-CI-Firmware.sh list
sh .github/diagnostics/Flash-CI-Firmware.sh preflight --artifact ARTIFACT_NAME
```

Windows 下使用 `.github\diagnostics\Flash-CI-Firmware.cmd -List` 和 `-PreflightOnly -Artifact ARTIFACT_NAME`。工具核对最新运行、提交、完整任务和产物、压缩包路径、偏移及校验和。预检不访问串口。可选的 `flash` 命令每次仅处理一个诊断包，需手动确认，请勿用于[恢复镜像](../firmware/README_ZH.md)。

播放器需要随附的解封装库，音频编解码组件限制在 2.6 以下，以兼容 Rev3 之前的芯片。USB 音频扩展保留独立的播放和文件接口。普通示例与出厂工程的差异见[芯片配置](../examples/common/README_ZH.md)。
