# MANTA Jetson 船端概览

Jetson Orin Nano 将画面、目标定位和飞控反馈接入同一套船端服务。控制页面提供手动驾驶、自主跟随和自主运镜。开发时可以从下面四条通路查找数据来源。

| 要回答的问题 | 主要实现 |
| --- | --- |
| UWB 雷达上的位置如何得到 | [USB 读取](backend/uwb_usb_reader.py) → [接收与状态](backend/uwb_usb_source.js) → [平滑输出](backend/uwb_smoothed_output.js) |
| 船为什么选择这个角度 | [U57 推理](scripts/cinematography_policy.py) → [运镜会话](backend/cinematography_session.js) → [执行器](backend/cinematography_executor.js) |
| 请求为什么没有转成实际运动 | [船体与云台协调](backend/cinematography_coordination.js) · [船体指令换算](backend/cinematography_drive.js) · [飞控回传](backend/mavlink_bridge.py) |
| 哪段视频对应这次决策 | [录像通道](backend/dual_recording.js) · [录像分段](backend/segmented_recording.js) · [实验记录](docs/EXPERIMENT_LOGGING_ZH.md) |

板端运行已发布的策略权重。训练与参数更新在独立环境中完成。复盘时保留策略原请求、执行结果和实际运动三类证据。

[控制手册](README.md) · [板端检查](QUICKSTART_CN.md) · [部署目录](../ROOT_MIGRATION_CN.md)
