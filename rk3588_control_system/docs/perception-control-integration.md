# 感知、船体跟随与自主运镜接入

此交接对应本地源码集成。GitHub 中的代码、模型和自动化测试不代表 Jetson 已部署、相机已标定或电机已完成实艇验收。

## 三层责任与下行控制

```mermaid
flowchart LR
  M1[一级：泳者 / 泳帽 / 船体模型] --> C[二级：云台单目感知]
  M1 --> S[二级：双目感知与深度、外参变换]
  U[二级：UWB 接收与标定] --> H[统一相对观测头 body_frd 米]
  S --> F[UWB 与双目位置融合]
  U --> F
  F --> H
  S --> H
  H --> B[三级：船体跟随控制器]
  H --> E[三级：运镜运动执行器]
  C --> P[云台帧与同帧目标框 → 构图策略]
  P --> E
  C --> G[独立云台视觉跟踪]
  U --> G
  B --> W[现有 MANUAL / ACRO / GUIDED 命令出口]
  E --> W
  W --> FCU[Pixhawk / 电机控制端]
```

- 一级只输出模型检测结果。`pink_cap_v1` 是单类二维检测器，不能输出米制距离。各模型内部输出不必相同，由二级适配。
- 二级负责采集时间、同帧关联、目标选择、标定和坐标转换。公共观测字段为 `schema_version`、`source`、`target_type`、`captured_at_ms`、`frame_id`、`status`、`image`、`model_confidence`、`position`。视觉外部接口另带生产者、序号和流代次；UWB 由内部适配器产生同一相对位置头。
- `position` 统一为以船体为原点的 **前、右、下（FRD），单位米**。`image` 是该感知器自己画面的原始像素框；两台相机的框不可互换。单目 `position` 永远为空。
- 三级只消费通过有效性检查的相对位置。`relative_position_control.js` 是到现有控制器 `telemetry.uwb` 字段的唯一兼容边界；此字段保留是兼容旧算法，不代表双目使用了 UWB。`positionSource` / `guidanceSource` 明确实际来源。
- 传感器 POST、模型进程和前端均不直接写电机。船体跟随按现有模式选择 `ROVER_DRIVE`、`ROVER_ACRO` 或 `ROVER_BODY_VELOCITY`；自主运镜走既有 `ROVER_DRIVE` 油门／转向请求，下位机完成实际电机输出。两种自动任务不能同时拥有船体控制。当前不是只发坐标点的下行协议，迁移协议需要下位机明确支持。

## 行为矩阵

| 模块与选择 | 船体相对位置 | 云台跟踪 / 构图 |
| --- | --- | --- |
| 船体跟随：仅 UWB | UWB 测距及方向 | 不启动视觉，不改变其他独立云台会话 |
| 船体跟随：UWB＋双目融合 | 两路一致时加权融合。仅一路有效时使用该路，冲突时保留 UWB。两路均失效时暂停推进 | 不启动或占用云台单目进程 |
| 船体跟随：双目视觉 | 所选目标的双目 FRD 坐标 | 不为定位额外启动云台模型；独立云台会话不受此定位选择影响 |
| 自主运镜：开启视觉 | 双目 FRD 坐标，**不使用 UWB 距离** | 云台独立单目识别同类目标；构图使用云台 JPEG 与其同帧目标框 |
| 自主运镜：关闭视觉 | UWB | 云台也切回 UWB 跟踪；构图策略仍读取云台画面，视觉目标框为空 |

来源切换不等于开始运动。切换前先停止正在运行的船体跟随；运镜的视觉切换会停止旧会话、清空旧帧与策略上下文，并重新经过启动条件。退出页面本身不应停掉其他模块。三种船体定位模式都不拥有云台识别进程；开始运镜需要单独取得云台控制权，有独立云台跟踪时由后端拒绝，不能静默抢占。

纯双目 / 视觉运镜中，双目无目标、无有效深度、超过 500 ms、时间倒退或生产者乱序时，不得沿用旧位置，也不回退到 UWB；船体控制进入中性/停止路径。云台在视觉模式丢失目标时停留，不以双目框或 UWB 冒充视觉测量。UWB＋双目的退回 UWB 行为是该融合模式的显式定义，不能沿用到纯双目或视觉运镜。

融合实现位于 `backend/uwb_stereo_fusion.js`。先检查置信度、采集时差、方位差及距离差，再计算 `p = (1-w) × p_uwb + w × p_stereo`，其中 `w = visionWeight × model_confidence`。默认距离差上限 2 m。融合时间取两个采集时间的较早值。

跟随期间 `followSource` 保持 `uwb+vision`。UWB 失效时，所选类别的双目测量必须有有效的船体坐标、足够的置信度且无目标歧义。观测同时受感知层 500 ms、融合配置和控制器时限约束。接管时 `status=stereo_only`、`guidanceSource=stereo`，保留原 UWB 标签身份供恢复时核对。仅有二维框不足以推进。两路均无效时 `status=waiting`、`guidanceSource=unavailable`，保持中性输出。有效位置恢复后重新评估，仍受近距保护和飞控状态检查约束。

融合头的 `frame_id` / `image_captured_at_ms` 对应真实双目画面，`contributors` 保留两源原始帧与采集时间。控制另保留两路有效测量中的最小距离用于近距硬门控，避免加权平均掩盖已经过近的目标。

`target_type` 是类别，不是跨相机人物身份。当前模型与接口没有自动确认“云台看到的泳帽”和“双目测距的泳帽”属于同一人的能力；上游应在单目标场景或已完成目标关联时发布选定目标。多泳者环境的跨相机身份关联仍需另行实现和验证，不能由类别相同推断身份相同。

## HTTP 与前端边界

完整感知字段与错误码见 [perception-interface-v1.md](perception-interface-v1.md)。

| 接口 | 用途 |
| --- | --- |
| `POST /api/perception/observations` | 板端本机感知生产者写入一帧观测，默认只接受真实 loopback socket 来源 |
| `GET /api/perception/state` | 查询当前感知通道、检测状态、坐标可用性与年龄，不启动设备 |
| `POST /api/uwb-vision/follow-source` | `{ "source": "uwb\|uwb+vision\|stereo", "vision_target": "swimmer\|swim_cap\|vessel" }`；来源和目标一次提交 |
| `GET /api/uwb-vision/state` | 返回服务端确认的来源、目标及融合/双目诊断 |
| `POST /api/uwb-follow/start` / `stop` | 沿用现有船体启动和停止，不另建双目电机接口 |
| `POST /api/cinematography/vision` | `{ "p_enabled": true, "vision_target": "swim_cap" }`；一次更新整条运镜来源组合 |
| `GET /api/cinematography/state` | `position_source`、`gimbal_tracking_source`、场景相对位置/轨迹/实测云台指向 |
| `POST /api/cinematography/start` / `stop` | 沿用现有运镜控制所有权与策略生命周期 |

前端以响应中的状态回显，不先假定切换成功。运镜 `vision_targets.*.available` 表示本地配置了云台模型文件，不代表工作进程已经加载；跟随接口的双目能力由实际加载回执与任务状态提供，未收到回执时配置状态可为未知。`gimbal_model` 与 `perception_task` 分别表示两路实际状态。每条相机链路只运行当前选中的一个类别；任务切换后旧代次的观测立即失效。加载期间保持船体中性输出。`vessel` 可保存为待配置目标，缺少模型时不能启动视觉运镜。

部署下载与单模型握手说明见 [Jetson 模型部署](jetson-model-deployment.md)及[感知任务接口](perception-interface-v1.md)。

## 可运行双目适配示例

`scripts/stereo_observation_producer.mjs` 不包含或伪造双目算法。上游需输出已完成左右同步、检测和真实深度计算的 NDJSON。每帧示例结构：

```json
{"captured_at_ms":1234567890123,"frame_id":"left/f42","status":"detected","image":{"width":1280,"height":720,"bbox_xyxy_px":[600,260,650,300]},"model_confidence":0.86,"depth_valid":true,"xyz_camera_m":[0.3,-0.1,5.0]}
```

这里的时间和数字只是格式示例。实际发送必须使用采集时的板端 epoch 毫秒，不能复制示例或在发送时改成当前时间来掩盖延迟。光学坐标是右、下、前（RDF），深度无效时设置 `depth_valid:false`，不得以旧坐标续传。

校准文件需包含 `calibration_id`、`rotation_body_from_camera`（3×3 实测旋转）和 `translation_body_m`（相机原点在船体系的米制平移）。转换为 `p_body = R × p_camera + t`。旋转需正交且行列式为 +1；示例不提供默认安装外参。此脚本适用于固定安装的双目相机；若双目装在可动云台上，应由实际适配器结合采集时刻姿态逐帧变换，不能使用本例的静态外参。

在板端项目目录运行：

```sh
# 默认仅校验并打印，不写入服务。
node scripts/stereo_observation_producer.mjs --calibration measured-calibration.json --sensor stereo-front --model pink_cap_v1 --target swim_cap < measured.ndjson
# 在线任务模式：实际双目程序接收任务并返回真实加载回执及观测。
node scripts/stereo_observation_producer.mjs --task-server http://127.0.0.1:3000 --calibration measured-calibration.json --sensor stereo-front --upstream python3 --upstream-arg actual_stereo_worker.py
```

脚本为每次进程启动创建 `stream_epoch`，维护单调序号并保留原帧时间；拒绝错误标定、过期数据和非本机提交地址。实际端口以板端服务配置为准。该示例没有运行或上传任何真实相机数据。

## 泳帽运行入口与验收边界

[模型目录](../models/pink_cap_v1/README.md) 保存权重、原始两份交付说明、哈希清单与脱敏训练摘要。`scripts/pink_cap_track.py` 使用现有共享云台帧接口，输出 `FRAME_RESULT`、`TARGET`、`STATUS`；只发送当前实测框，没有框推测距离或模型进程电机输出。选框使用近期实测 IoU 关联，否则取最高模型分数；这不是训练目录参考程序完整评估流程的复制，不能继承其评测结论。

源码检查与自动化测试覆盖坐标方向、失效、乱序、重启代次、来源切换、控制路由以及界面响应。以下仍需板端验收：

1. 上游双目采集/深度程序、左右内参和船体外参；目标关联一致性。
2. Jetson Python / Ultralytics 环境与 PT 推理，必要时在目标板另行导出 ONNX、构建 TensorRT；当前没有可交付 engine 或板端速度结论。
3. 架空推进器下核验方向、停止、断流、模式互斥；随后由现场人员完成实艇闭环。GitHub 推送不执行这些步骤。

## 本次本地验证记录

- 相关 Node 测试：`node --test test/*.test.mjs`，90 项通过、1 项媒体运行集成测试因缺少专用运行环境而跳过。包括真实服务器控制函数配硬件桩的运动出口/停止验证，不是实物运动测试。
- 项目检查：JavaScript、JSON、systemd 模板通过；Windows 下未执行 Python / Bash 检查。新增 `test/test_pink_cap_track.py` 保留供 Python 环境运行，本次未执行。
- WebKit 横屏：1024×768、844×390、667×375，检查单次来源请求、失败回滚、运行锁定、定位失效清空、视觉关闭与云台独立状态；使用模拟数据 / 接口 fixture。
- UI 顺序迭代：frontend-design 确立来源/目标及两路状态层次；Taste 删除重复模型启动入口和无关标定；Emil 修复异步回显及轮询抢页面；Impeccable 检查触控尺寸、无效状态和深浅主题原生控件。后续确认 UWB＋双目后沿用布局并替换为双目配置语义。
