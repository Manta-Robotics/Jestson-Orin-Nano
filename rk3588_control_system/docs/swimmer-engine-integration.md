# 游泳者模型与 engine 接入

## 模型契约

当前泳者模型为 `yolov8n_head_944_512_30e`，类别顺序固定为 `0=swimmer`、`1=head`。控制台目标仍是一个 `swimmer` 选项；它调用一个双类别检测模型，并分别运行人体和头部两个 ByteTrack，再由交付的选点规则选出一个头部目标。

`models/swimmer_head_v2/source.pt` 是便携构建源，6,203,171 字节，SHA-256：

```text
434dfb69cc059307ece4efde2093ea0b8000f4378d3184f976aafbea0ca8340c
```

该 PT 只用于构建 engine，不是服务端推理的回退项。后端泳者入口仅接受与当前版本、类别、输入尺寸、源哈希和运行元数据匹配的已安装 engine；缺失、损坏或旧版 engine 会保持未就绪，不能静默读取旧的 `scripts/best.pt`。

交付包没有 ONNX 或 TensorRT engine。源码仓库提供构建入口，不代表已经在目标 Jetson 构建、执行或验收 engine。模型来源与文件校验见 [manifest.json](../models/swimmer_head_v2/manifest.json)，许可和来源说明保存在同目录。

## 目标 Jetson 环境

泳者工作进程使用独立 Python 环境，由 `SWIMMER_PYTHON_EXEC` 选择。`SWIMMER_LD_LIBRARY_PATH` 仅影响泳者。泳帽、船体等原视觉任务使用 `VISUAL_PYTHON_EXEC`（如有配置）或原 `PYTHON_EXEC`，不自动切换到泳者依赖环境。

先准备与目标 JetPack 匹配的 NVIDIA PyTorch、torchvision 和 TensorRT，再在泳者专用环境安装 [requirements-swimmer.txt](../requirements-swimmer.txt)。交付算法硬检查 `ultralytics==8.4.59`；NumPy/SciPy/lap 等版本按该文件，不将桌面通用 Torch wheel 强行覆盖板端 CUDA 环境。安装前检查 pip 计划并约束已有的 NVIDIA Torch/torchvision 版本；模型导出所需 ONNX 工具也须预先安装。

## 构建和激活

所有命令在 `rk3588_control_system` 目录执行。路径中的 Python 必须是上面的泳者专用环境。

```sh
/path/to/swimmer/python scripts/export_visual_engine.py \
  --target swimmer --weights models/swimmer_head_v2/source.pt
```

该命令在目标 Jetson 构建固定 `1×3×512×512`、FP32、无内置 NMS 的 engine，并加载验证、生成 `release.json`。按命令输出的真实路径本地激活：

```sh
node scripts/install_visual_engine.mjs --target swimmer \
  --manifest models/installed/build-ACTUAL-ID/release.json \
  --local-engine models/installed/build-ACTUAL-ID/swimmer.engine \
  --python /path/to/swimmer/python
```

安装程序核对文件字节数、SHA-256、源 PT 哈希、类别、512×512 输入、FP32、固定 letterbox 和运行环境，实际加载并推理后才更新 `models/installed/registry.json`。`models/installed/` 是板端生成目录，不提交 Git。安装失败不激活该文件，旧版本不满足新模型契约时仍保持未就绪。

若需供其他同环境 Jetson 下载，构建时额外传入真实的 `--url https://YOUR-MODEL-HOST/swimmer.engine`，由负责人发布 engine 和清单。接收板执行相同安装命令并去掉 `--local-engine`，程序按清单下载。未发布时不要填写一个假地址当作已经可以下载。下载／本地安装都执行同样的哈希和运行验证。没有 source 或 engine 的机器不能只靠说明文件完成推理。

## 与原交付推理的区别

原交付采用长边 512、stride-32 矩形填充，16:9 实际为 288×512；这里为便于固定 engine 部署，明确使用 512×512 的 `rect=False` letterbox。默认 FP32 保留原精度类型，但预处理形状发生变化，因此不能继承原交付逐帧数值一致、81.58 FPS 或历史评估结果。固定 engine 的精度和速度须在目标 Jetson 重新检查。

检测阈值 0.10、class-aware NMS IoU 0.50、max_det=300。人体和头部 ByteTrack 保留交付参数：high=0.25、low=0.10、new=0.25、buffer=30、match=0.85、fuse_score=false；原始检测索引修复和选头规则保留。参数中的帧数指实际处理的帧数，不能把源视频帧率直接当作实时跟踪频率。

## 云台、运镜与双目接口

服务端启动 `scripts/swimmer_engine_track.py`，参数来自模型注册表，输入强制为共享云台帧源。旧 `gimbal.swimmer.weights`、旧相机地址和旧的单类别跟踪参数不再覆盖新入口。

- 每台相机持有自己的检测实例和双 ByteTrack 状态，不混用画面、帧 ID 或跟踪 ID。
- 仅 `state=observed`、有合法 `selected_head` 和瞄点时输出控制 `TARGET`。原图实测 head 框用于 `FRAME_RESULT`／构图；同帧滤波头部中心用于云台瞄点。
- `predicted` 的最多三帧外推只保留为诊断状态，不发送新的实测控制目标；`lost`、残留旧 ID、过期帧不能续期控制。
- 共享帧的 `frame_id/stream_epoch/obs_ns` 保留到输出。流重连、图像尺寸变化或超时断档会重建跟踪状态，禁止把旧流目标继续当当前测量。
- 首次实际推理成功并检查两类顺序、FP32 后，帧结果才证明模型可用。安装记录和文件存在不等于实时模型／位置就绪。

双目任务中的 `target_type` 仍为 `swimmer`，`model_id` 改为 `yolov8n_head_944_512_30e`；回执旧 `model_id:swimmer` 会被拒绝。双目负责人可复用 `scripts/swimmer_tracking/tracking.py` 的 `TrackingStage.update(detections, frame, index)`：输入原图坐标的 `[x1,y1,x2,y2,confidence,class]`，每个独立流从 index=0 连续递增。对选中的同一头部测深，输出 `body_frd` 米制位置；模型检测框自身不是距离。

实时桥接遵守 [统一感知任务协议](perception-interface-v1.md)。新交付没有相机 SDK、双目深度或标定实现，仍由实际双目模块完成；不得把新模型导入当作双目三维链路已验收。

## 最小验收

1. 新源 PT 哈希及类别正确；导出、安装和首帧 engine 推理成功。
2. 运行进程实际加载 `.engine`，缺 engine 时不能转用 PT。
3. 低分续接、换 ID 重确认、短时预测和丢失语义符合交付；预测不会变成新的测量。
4. 云台／双目各自处理画面，切换目标后旧代结果失效，断流停控。
5. 在目标 Jetson 检查固定形状带来的精度／延迟变化，再完成实际云台和船体闭环验证。
