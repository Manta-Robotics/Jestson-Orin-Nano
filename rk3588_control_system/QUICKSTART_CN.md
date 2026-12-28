# Jetson Orin Nano 快速检查

## 在已部署的船上查看

```bash
cd ~/MANTA-Jetson/jetson_control_system
bash SETUP_HELP.sh
curl -fsS --max-time 3 http://127.0.0.1:3000/health
```

第一条检查列出设备树型号、运行环境和 systemd 服务状态。第二条检查访问控制页后端。两项检查都不会启动运镜、录制或推进器。

## 在手机或电脑上查看

1. 在同一网络打开 `http://<Jetson 地址>:3000/`，按[配对说明](docs/CONTROL_ACCESS.md)连接。
2. 在页面核对设备连接、Pixhawk 心跳、UWB 定位和云台反馈。视频有画面也要单独核对姿态更新时间。
3. 如需查看已有试验，进入日志页面按时间定位[录像与事件](docs/EXPERIMENT_LOGGING_ZH.md)。如有异常，先查[运行维护](docs/OPERATIONS.md)。

## 首次部署

参阅[新板迁移](../ROOT_MIGRATION_CN.md)和[模型部署](docs/jetson-model-deployment.md)。仓库只提供服务模板及脱敏示例。Jetson 的本机配置、推理环境和标定需按硬件准备。
