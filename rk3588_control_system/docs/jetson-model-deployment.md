# Jetson 视觉模型部署与双目交接

本文约定烧录系统后如何安装模型和接入双目感知。三种目标为 `swimmer`（泳者）、`swim_cap`（粉色泳帽）、`vessel`（另一艘船）；每条相机链路只运行当前选中的一种。云台单目与双目使用各自的图像和推理实例，不共享目标框、深度或工作进程。

## 运行文件与准备条件

模型契约位于 `config/visual-models.json`。泳者使用 `yolov8n_head_944_512_30e` 的双类别检测与双 ByteTrack，运行仅允许已安装 engine；`models/swimmer_head_v2/source.pt` 只作构建源，不回退到旧 PT。泳帽使用 `models/pink_cap_v1/pink_cap_yolov8n_v1.pt` 或匹配 engine；船体尚无模型，需模型负责人提供单类检测权重和类别名。泳者独立环境、构建和接口见 [游泳者 engine 接入](swimmer-engine-integration.md)。

需要模型负责人提供：每个 engine 的 HTTPS 下载地址、SHA-256、字节数、目标类别、输入尺寸、TensorRT/CUDA 版本和 GPU compute capability。仓库未提供现成 engine 下载地址；部署时使用负责人发布的 `release.json`。不要把 Windows / 其他 GPU 构建的 engine 当成 Jetson 通用文件。

板端先准备与 JetPack 匹配的 CUDA、TensorRT 和 NVIDIA PyTorch，再安装本项目的 Python 依赖（Ultralytics 范围见 `requirements.txt`）。使用已有通过 CUDA 检查的 Python 环境；不要用桌面通用 PyTorch wheel 覆盖板端环境。部署者需记录所用 JetPack 与依赖版本。Node.js 要求见 `package.json`。本文命令均在 `rk3588_control_system` 目录执行。

## 下载并接入已发布 engine

先停止实际使用该模型的视觉任务。在目标 Jetson 上使用真实的发布清单路径和实际 Python 路径：

```sh
node scripts/install_visual_engine.mjs --manifest /path/to/release.json --target swim_cap --python /path/to/jetson/python
```

安装程序仅通过 HTTPS 下载，核对字节数与 SHA-256，然后使用指定 Python 检查实际架构、TensorRT/CUDA 版本及 GPU 能力，加载 engine 并执行一次推理，核对类别。成功后才原子更新 `models/installed/registry.json`；失败保留原激活记录。`models/installed/` 为板端生成目录，不提交源码仓库。

清单结构如下，所有占位值都必须替换成实际发布信息：

```json
{
  "schema_version": 1,
  "engines": [{
    "target_type": "swim_cap", "model_id": "pink_cap_v1",
    "url": "https://YOUR-MODEL-HOST/pink_cap_v1.engine",
    "bytes": 0, "sha256": "REPLACE_WITH_64_HEX_DIGITS",
    "class_names": ["pink_cap"], "input_size": [416, 768],
    "runtime": {
      "architecture": "aarch64", "tensorrt": "EXACT_VERSION", "cuda": "EXACT_VERSION",
      "compute_capability": [0, 0]
    }
  }]
}
```

相同命令可选择 `swimmer` 或 `vessel`。泳者固定 512×512、FP32，类别顺序为 `[swimmer,head]`；泳帽为 416×768、单类 `pink_cap`；船体默认预留 640×640 单类模型。模型版本、类别和尺寸必须与 `config/visual-models.json` 一致。泳者清单还必须有匹配的 `source_sha256`、`precision:fp32`、`preprocessing:fixed_letterbox` 及 `runtime.ultralytics:8.4.59`。

泳者只解析匹配新版本的已安装 engine；缺失或校验失败保持不可用。其他类别优先解析已验证 engine，再按各自配置决定是否允许 PT。船体默认没有 PT fallback。云台船体与泳帽共用 `visual_target_track.py`；泳者使用专用 `swimmer_engine_track.py`。安装文件存在只代表可配置，推理就绪需实际帧结果与回执。

## 没有 engine 时在目标板构建

ONNX 是模型交换／转换格式；当前 PT 推理路径不要求用户另外下载 ONNX。采用 TensorRT 部署时，可由本机导出流程生成中间 ONNX 后构建 engine。使用与项目依赖范围一致的 Ultralytics，执行：

```sh
/path/to/jetson/python scripts/export_visual_engine.py --target swim_cap --weights models/pink_cap_v1/pink_cap_yolov8n_v1.pt --url https://YOUR-MODEL-HOST/pink_cap_v1.engine
```

脚本在 `models/installed/build-<id>/` 导出固定输入、batch=1、无内置 NMS 的 engine；默认 FP16，泳者按契约使用 FP32。加载验证后生成带真实哈希及运行环境的 `release.json`，不会上传。构建命令也可省略 `--url`，随后安装时用 `--local-engine <实际engine路径>` 本地激活；没有本地文件时才从清单的真实 HTTPS 地址下载。软件或硬件不匹配时重新构建，导出不等于完成精度和实艇验收。

## 双目负责人需要实现的部分

控制端提供任务请求、加载回执与观测接口，详细字段见 [perception-interface-v1.md](perception-interface-v1.md)。双目模块负责以下流水线：

1. 读取当前任务（含 `request_id`、代次、`target_type` 和期望 `model_id`）。无任务时释放模型或停止推理。
2. 任务变化时，停止并等待上一推理实例退出，清空旧帧和目标关联，再只加载当前类别的模型。云台使用独立相机和实例，不要启停云台进程。
3. 加载并实际预热成功后回执 ready；失败回执 error。观测附带当前任务标识，不能把旧泳者结果换标签为船体结果。旧任务回执或观测会被控制端拒绝。
4. 采集同步双目帧，在同一目标框上计算有效深度，使用实际相机到船体外参转换到 `body_frd`（前、右、下，米）。如果双目随云台转动，必须用采集时刻的姿态逐帧变换。
5. 提交二维框与相对位置；无目标、无深度或断流时立即使观测失效。统一 `target_type` 不是人物／船只身份，场景多目标关联仍由实际感知模块保证。

`scripts/stereo_observation_producer.mjs` 提供坐标发布参考；任务轮询桥接示例见接口文档。它们没有实现相机 SDK、左右帧同步或深度算法，需要与实际双目程序接上。云台构图继续使用云台帧与其同帧单目框，不能套用双目画面框。

双目程序根据任务的 `model_id`，从同一 `models/installed/registry.json` 解析该目标的已安装 engine 路径、类别和输入尺寸；没有已安装 engine 时，仅在配置允许且板端环境已验证时使用 `config/visual-models.json` 的 PT fallback。云台和双目可以加载同一只读 engine 文件，但各自创建推理上下文、帧队列和目标关联，避免两台相机竞争同一采集设备或混用上一帧结果。

## 控制与现场验收

当前自主运镜在 Jetson 根据相对位置和策略计算运动需求，经既有 `ROVER_DRIVE` 向下位机发送油门与转向；下位机完成飞控和电机输出。当前不是“只发送定位／目标点”的协议。自主运镜的最终输出检查两侧连续混控需求：任一侧请求反转（包括原地转向）时，两侧同时回到配置的静止 PWM，并下发零油门、零转向；默认静止值为 1500/1500。前进且两侧均不反转的请求保持正常执行。该限制仅作用于自主运镜，不改变原自主跟随或手动驾驶。

烧录后先验证 engine 加载及两路相机独立运行，再检查三个目标切换、旧帧隔离、双目深度和方向、断流停控及下位机禁倒退时的转向。最后完成现场闭环验收。没有船体权重时界面应显示“待配置”，不能显示已识别或可启动。

参考：[Ultralytics TensorRT 导出](https://docs.ultralytics.com/integrations/tensorrt/)，[NVIDIA TensorRT engine 兼容性](https://docs.nvidia.com/deeplearning/tensorrt/latest/inference-library/engine-compatibility.html)。
