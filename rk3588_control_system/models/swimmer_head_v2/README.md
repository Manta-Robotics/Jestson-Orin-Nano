# Swimmer/head engine source

模型 ID：`yolov8n_head_944_512_30e`；类别为 `[swimmer, head]`。

`source.pt` 是交付的便携权重，仅供目标 Jetson 构建 engine。服务端运行只使用已验证安装的 `.engine`，没有 PT 回退。文件大小及 SHA-256 见 `manifest.json`。运行 ByteTrack 参数见 `bytetrack.yaml`；头部选点和两个独立跟踪器实现位于 `scripts/swimmer_tracking/`。

当前没有随包 engine。构建、安装、专用 Python 环境及双目接口见 [游泳者 engine 接入](../../docs/swimmer-engine-integration.md)。固定 512×512 FP32 engine 与原矩形填充不同，不能继承交付包的数值一致性或性能结论。

许可证和第三方来源见 `LICENSE`、`THIRD_PARTY_NOTICES.md`。本目录不包含训练数据、评估历史、视频或训练环境。
