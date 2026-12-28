# MANTA 船端控制软件 | NVIDIA Jetson Orin Nano

这套软件运行在水面摄影船上。Jetson 接收 UWB、相机和飞控数据，生成船体与云台控制请求。Pixhawk 通过 USB 与 Jetson 通信，SIYI A8 通过以太网接收云台命令并提供视频。

[快速检查](QUICKSTART_CN.md) · [系统架构](docs/ARCHITECTURE.md) · [维护与故障定位](docs/OPERATIONS.md) · [代码贡献](CONTRIBUTING.md)

## 连接和查看

现役板端的工作入口是 `~/MANTA-Jetson/jetson_control_system`。以下命令仅读取设备和服务状态。

```bash
cd ~/MANTA-Jetson/jetson_control_system
bash SETUP_HELP.sh
curl -fsS --max-time 3 http://127.0.0.1:3000/health
```

在同一网络打开 `http://<Jetson 地址>:3000/`，按[配对说明](docs/CONTROL_ACCESS.md)连接。`/health` 响应只表明 Web 服务可访问。运行中还要分别观察飞控心跳、目标定位、云台姿态与视频时间戳。查看已配对的 `GET /api/status` 时，支持主板识别的后端会提供 `data.controlBoard.name` 和 `data.controlBoard.platform`。

## 三个控制入口

| 控制页 | 谁选择机位 | 从哪里读代码 |
| --- | --- | --- |
| 手动驾驶 | 操作员给出推进和转向请求 | [控制台](frontend/mobile-preview-kimi-k26.html) → [后端](backend/server.js) → [飞控桥接](backend/mavlink_bridge.py) |
| 自主跟随 | 操作员选后方、左侧或右侧，控制器持续修正相对位置 | [USB UWB](docs/JETSON_USB_UWB.md) · [Jetson 侧跟随](docs/SIDE_FOLLOW.md) · [双目融合](docs/UWB_VISION_FUSION.md) |
| 自主运镜 | U57 策略决定移动取景、相对保持或原地保持，执行层协调船体和 A8 | [运镜说明](docs/ONBOARD_CINEMATOGRAPHY_ZH.md) · [权重清单](models/cinematography/manifest.json) · [船台协调](backend/cinematography_coordination.js) |

自主运镜只提供 PPO。默认关闭目标检测 P，策略仍读取画面，UWB 为执行层提供相对位置与云台指向。开启 P 后，双目提供位置，云台使用单目跟踪。选择目标和指定机位属于不同操作。

## 视频、温度与实验记录

- A8 主画面、01 左副双目、02 主双目和 03 右副双目可分路录制。每一路有独立的状态。开启运镜不会自动开启录像。[录像说明](docs/VIDEO_RECORDING.md)
- Jetson 温度取有效热区的最高读数。飞控温度来自 Pixhawk。没有有效飞控温度时页面显示 `--`。
- [实验日志](docs/EXPERIMENT_LOGGING_ZH.md)将原始策略决策、执行结果和录像时间对应起来。分析动作时，先查意图编号，再看执行输出、飞控回传和视频。

## 部署与开发

现役服务通过 `MANTA_CONFIG_FILE` 读取部署账户的 `~/.config/manta/jetson-web.json`。服务路径、USB 设备和相机标定以目标机为准。新板按[迁移说明](../ROOT_MIGRATION_CN.md)和[视觉模型部署](docs/jetson-model-deployment.md)准备。仓库中的 `quickstart.sh` 与 `scripts/install_boot_services.sh` 属于早期硬件安装流程，不适用于这台 Jetson。

在独立开发副本中运行 `npm ci`、`npm test` 和 `npm run check`。测试依赖、板端模型与相机硬件分别核对。
