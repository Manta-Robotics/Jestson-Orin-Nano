# Jetson Orin Nano 快速检查

## 已部署的船

```bash
cd ~/MANTA-Jetson/jetson_control_system
bash SETUP_HELP.sh
curl -fsS --max-time 3 http://127.0.0.1:3000/health
```

在同一网络打开 `http://<Jetson 地址>:3000/`，按[控制配对说明](docs/CONTROL_ACCESS.md)连接。健康检查只证明 Web 有响应。飞控心跳、UWB 定位、云台反馈和视频需要分别查看。

## 新环境

从[仓库首页](../README.md)获取源码。GitHub 的 `deploy/jetson` 提供脱敏的服务和配置示例。先核对实际账户、路径、串口、网口、相机标定与[模型环境](docs/jetson-model-deployment.md)。现役板端使用 `MANTA_CONFIG_FILE` 指定本地配置。保留设备密钥和模型在设备本地。

下方旧板安装脚本依赖 Rockchip overlay，不适用于 Jetson。

<details>
<summary>展开旧版硬件与部署资料（仅供 RK3588 历史追溯）</summary>

# 快速开始

项目以 Git 仓库所在目录为运行目录，不绑定固定绝对路径；systemd 是唯一服务管理方式。仓库部署的是 MANTA 应用，不负责烧写 RK3588 的 Ubuntu 系统镜像。新板需先安装兼容的 LubanCat Ubuntu 22.04/24.04 aarch64 镜像并联网。

```bash
git clone <你的仓库地址> Pixhawk_RK3588
cd Pixhawk_RK3588/rk3588_control_system
sudo bash quickstart.sh
```

安装会为每块板单独生成热点密码和蓝牙 PIN，保存到权限为 `0600` 的 `/etc/manta/manta.env`；Git 中不保存通用密码。脚本只安装并启用服务，不会启动 MANTA 服务或自动重启板子。

默认硬件接口与原板一致：Pixhawk TELEM2 使用物理针脚 8/10/6、`/dev/ttyS1 @ 115200`，安装时启用 UART1 overlay；云台使用物理针脚 5/3/9、`/dev/ttyS3 @ 115200`，安装时启用 UART3 overlay。

网页前端提供设备状态、控制、视频、云台和 GPS 地图。地图与运行资源由 MANTA 板本机提供。

只做无副作用检查：

```bash
bash quickstart.sh --check-only
```

已有依赖和离线包时可使用 `--offline`。如果暂不确认相机/UART overlay，增加 `--skip-boot-config`。

安装完成后检查：

```bash
bash scripts/status_report.sh
sudo bash scripts/python_service.sh scripts/manta_doctor.py --installed
systemctl status manta-backend.service manta-bridge.service manta-gimbal-stream.service manta-mediamtx.service
```

手机连接 `Manta-Control`，打开 `http://10.42.0.1:3000`。

接线、视频、4K、故障排查与安全要求见 [README.md](README.md)。

</details>
