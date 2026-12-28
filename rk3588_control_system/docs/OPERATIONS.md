# Jetson 运行维护

## 无需重启的检查

```bash
cd ~/MANTA-Jetson/jetson_control_system
bash SETUP_HELP.sh
curl -fsS --max-time 3 http://127.0.0.1:3000/health
journalctl -u manta-backend -u manta-bridge -n 40 --no-pager
```

| 现象 | 先核对 |
| --- | --- |
| 控制页打不开 | 检查 `manta-backend`、3000 端口和客户端网络。`/health` 只反映 Web 服务 |
| 能连接，飞控未上线 | 查看 `manta-bridge` 及本机 `serial_port` 对应的 USB 设备。保留设备唯一标识在本地 |
| 有 UWB 数据，跟随无响应 | 对照[USB UWB](JETSON_USB_UWB.md)核对定位有效性、数据时间、模式和暂停原因 |
| A8 反馈与画面同时中断 | 先核对云台供电和 `gimbal.network_interface` 对应的有线链接，再分别看 UDP 姿态、视频接入和预览服务 |
| 预览正常但找不到录像 | 检查实际选择的录像通道、分段与磁盘空间，按[实验日志](EXPERIMENT_LOGGING_ZH.md)定位 |

## 发布与回退

静态页面刷新后加载。服务代码由对应进程启动时读取。需要停服时，先与现场人员协调，停止运镜、跟随和录像，核实飞控已解除武装及推进输出中立。检查受影响的服务和日志。保留上一个可用版本与本机配置，再执行已安排的维护。

板上可能同时存在开发者未提交的文件。同步前比较目标文件，保留本机标定、服务配置和虚拟环境。避免用整仓重置覆盖现场修改。配对与权限见[控制访问](CONTROL_ACCESS.md)。
