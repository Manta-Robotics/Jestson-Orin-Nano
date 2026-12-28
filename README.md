# MANTA | Jetson Orin Nano 船端控制系统

MANTA 是一艘自主跟拍游泳者的水面摄影船。Jetson 负责定位处理、拍摄决策、控制台与视频，Pixhawk 负责连接推进系统，SIYI A8 负责云台和主画面。操作员可以手动驾驶，选择后方或左右侧跟随，也可以让 PPO 自主选择机位。

## 现役板端

| 项目 | 2026-12-28 实机核对 |
| --- | --- |
| 主控 | NVIDIA Jetson Orin Nano 开发套件，设备树标识为 Super，6 核 aarch64 |
| 系统 | Ubuntu 22.04.5 LTS，L4T 36.4.7，内核 `5.15.148-tegra` |
| 运行环境 | Node.js 22.22.3，Python 3.10.12，GPU 环境安装了 NVIDIA PyTorch 2.5.0a0 和 TensorRT 10.3.0 |
| 飞控与定位 | Pixhawk 经 USB 串口连接，UWB 由独立 USB 接收器采集，两者均配置为 115200 波特 |
| 拍摄 | SIYI A8 通过网口传输 UDP 控制与 RTSP 视频。A8、01 左副双目、02 主双目、03 右副双目可分路录像 |
| 策略 | [U57 版本清单](rk3588_control_system/models/cinematography/manifest.json)，按需启动推理 |

## 从哪里开始

- **现场查看**　在同一网络打开 `http://<Jetson 地址>:3000/`。首次连接使用本机配对码，先核对控制权、飞控、UWB 和云台各自的状态。[配对与权限](rk3588_control_system/docs/CONTROL_ACCESS.md)
- **板端维护**　进入 `~/MANTA-Jetson/jetson_control_system`，运行 `bash SETUP_HELP.sh` 查看主板和服务信息。[快速检查](rk3588_control_system/QUICKSTART_CN.md) · [运行维护](rk3588_control_system/docs/OPERATIONS.md)
- **代码阅读**　[Jetson 软件手册](rk3588_control_system/README.md) · [PPO 自主运镜](rk3588_control_system/docs/ONBOARD_CINEMATOGRAPHY_ZH.md) · [系统架构](rk3588_control_system/docs/ARCHITECTURE.md) · [USB UWB](rk3588_control_system/docs/JETSON_USB_UWB.md) · [侧向跟随](rk3588_control_system/docs/SIDE_FOLLOW.md) · [视觉融合](rk3588_control_system/docs/UWB_VISION_FUSION.md) · [实验日志](rk3588_control_system/docs/EXPERIMENT_LOGGING_ZH.md)
- **另配设备**　[Jetson 部署参考](https://github.com/Manta-Robotics/Jestson-Orin-Nano/blob/main/deploy/jetson/README.md) · [视觉模型](rk3588_control_system/docs/jetson-model-deployment.md) · [Stonefish SITL 仿真](https://github.com/Manta-Robotics/Stonefish_SITL)

## 获取源码

```bash
git clone https://github.com/Manta-Robotics/Jestson-Orin-Nano.git MANTA-Jetson
cd MANTA-Jetson/jetson_control_system
```

`jetson_control_system` 是应用入口。GitHub 文件树和现役服务保留原有物理目录名。[目录对应关系和新板迁移](ROOT_MIGRATION_CN.md)说明了两个路径如何访问同一份代码。

现役 Jetson 读取本机 `~/.config/manta/jetson-web.json`。仓库中的部署示例需要按设备配置。私有凭据、预编译引擎、录像和实测日志保留在板端。部署时以 Jetson 的实际 USB 设备、网口和相机标定为准。

## License

MIT
