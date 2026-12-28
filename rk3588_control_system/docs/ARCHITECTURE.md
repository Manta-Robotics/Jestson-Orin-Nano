# Jetson 船端架构

## 控制与反馈

```text
浏览器 ── HTTP / Socket.IO :3000 ── manta-backend
                                    ├─ UDP 14551/14552 ── manta-bridge ── USB ── Pixhawk
                                    ├─ USB UWB 定位与跟随
                                    ├─ PPO 运镜会话 ── 意图、执行与云台协调
                                    └─ SIYI UDP ── 以太网 ── A8
```

- 手动驾驶使用操作员输入。自主跟随可选后方、左侧和右侧，换位置前需停止跟随。现役配置开启 `uwb_follow.jetson_uwb_only`，侧向控制分支见 [uwb_side_follow_jetson.js](../backend/uwb_side_follow_jetson.js)。
- 自主运镜使用 [U57](../models/cinematography/manifest.json)。[运镜会话](../backend/cinematography_session.js)负责启停和状态，[执行器](../backend/cinematography_executor.js)处理请求。[船体与云台协调](../backend/cinematography_coordination.js)和[推进换算](../backend/cinematography_drive.js)是独立的执行环节。跟随模式中的 UWB 选项和运镜中的 PPO 策略分属不同入口。
- 检查一次动作时，依次看策略请求、执行输出、飞控回传和真实运动。控制台连接成功只能证明页面已连接。

## 视频与记录

| 服务 | 责任 |
| --- | --- |
| `manta-gimbal-route` | 为 A8 建立专用网口路由 |
| `manta-mediamtx`、`manta-gimbal-stream`、`manta-whep-video-relay` | 接入云台视频，为处理和远程预览提供视频通路 |
| `manta-stereo-depth`、`manta-stereo-views` | 双目深度与各视角输出 |
| `manta-backend` | 提供页面、控制 API 和 A8、左副、主、右副四路录像管理 |
| `manta-experiment-logger` | [实验记录与录像索引](EXPERIMENT_LOGGING_ZH.md) |

## 配置

现役后端和桥接器通过 `MANTA_CONFIG_FILE` 读取 `~/.config/manta/jetson-web.json`。仓库保留 RKNN 转换工具及兼容配置，具体部署以目标板的设备、模型和服务环境为准。[设备检查](OPERATIONS.md)
