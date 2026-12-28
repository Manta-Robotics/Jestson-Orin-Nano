# Jetson Orin Nano 板端目录与新机部署

## 从现役设备进入

```bash
cd ~/MANTA-Jetson/jetson_control_system
pwd -P
bash SETUP_HELP.sh
```

`pwd -P` 显示服务实际使用的物理路径。以下两列指向同一份工作树。

| 日常入口 | 现役设备上的物理位置 |
| --- | --- |
| `~/MANTA-Jetson` | `~/Pixhawk_RK3588` |
| `~/MANTA-Jetson/jetson_control_system` | `~/Pixhawk_RK3588/rk3588_control_system` |

目录名沿用原有服务配置，设备型号由 Linux 设备树确定。虚拟环境、systemd 服务和双目程序可能保存绝对路径。改动链接下的文件会直接改动运行目录。

## 准备另一台 Jetson

1. 从[仓库首页](README.md)获取代码。首次检出时可将克隆目录命名为 `MANTA-Jetson`。若当前系统没有检出符号链接，直接进入克隆目录下的 `rk3588_control_system`。
2. 对照 [Jetson 部署参考](https://github.com/Manta-Robotics/Jestson-Orin-Nano/blob/main/deploy/jetson/README.md) 核对运行账户、服务工作目录和启动文件。服务模板使用的是现役机路径，新机克隆位置可能不同。
3. 从实际设备确认 Pixhawk USB 串口、UWB 接收器、A8 网口和相机标定。部署账户的 `~/.config/manta/jetson-web.json` 由 `MANTA_CONFIG_FILE` 指定。
4. 按目标机环境准备模型和虚拟环境。连接实物前先执行[只读检查](rk3588_control_system/QUICKSTART_CN.md)。
