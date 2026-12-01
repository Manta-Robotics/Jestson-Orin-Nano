# 统一感知输出接口 v1

实现：`backend/perception_service.js`。L1 模型保留各自检测输出；L2 普通相机 / 双目适配器调用模型并输出本协议；L3 控制器只消费当前选择的源与目标，不重新运行模型。此服务不切换驾驶模式、不发送电机或云台命令。

## 传输与订阅

- `POST /api/perception/observations`：单帧观测。默认只接受板端 loopback socket，不信任 `X-Forwarded-For`。外部设备通过板端适配器输入；不要用无鉴权反向代理把此接口暴露给浏览器或局域网。
- `GET /api/perception/state`：返回 `success` 与 `data`，含 mono/stereo × swimmer/swim_cap/vessel 六个通道的实时能力、未过期观测及 `task`。`available` 仅表示有新鲜生产者数据，`detected` 表示当前帧检出目标，`position_available` 表示有有效标定坐标。文件存在不等于这些能力可用。
- 板内工作线程可直接调用 `service.ingest(packet)`，返回 `{ok,statusCode,observation}` 或 `{ok:false,statusCode,code,message}`。
- 控制器调用 `service.latest(source,target_type)`，得到直接的规范观测对象和 `age_ms`，没有嵌套的 `observation` 包装；缺失/超时返回 `null`。新鲜 `no_target` 对象仍返回，必须立即停止使用之前的目标位置。
- 工作线程停止、错误或媒体流断开时调用 `service.invalidate(source,target_type,sensor_id?)`；重放防护历史会保留。

板端发送示例（必须先确认当前双目任务并完成 loading/ready 回执；JSON 文件由真实采集适配器即时生成，不修改采集时间来刷新旧帧）：

```sh
curl --fail-with-body -H 'Content-Type: application/json' \
  --data-binary @/run/manta/stereo-observation.json \
  http://127.0.0.1:3000/api/perception/observations
```

后端端口以实际部署为准。这个入口只提交感知数据；控制器是否启用、选择哪一路以及手动/自动优先级仍由控制端管理。

仓库提供 [stereo_observation_producer.mjs](../scripts/stereo_observation_producer.mjs)，从真实 NDJSON 观测读取二维框与相机光学 XYZ，使用显式标定文件转换到船体 FRD。离线模式只打印；在线模式轮询当前任务，把任务交给一个实际上游进程，并核验回执和同任务观测后提交。它不包含或模拟模型推理、采集或深度算法。标定格式示例只说明结构，不是已测量的安装标定。完整控制源选择及联调说明见 [perception-control-integration.md](perception-control-integration.md)。

## 双目任务与模型就绪

`PerceptionTaskService` 维护一项目标需求，`setDemand(owner,target)` 的目标为 `swimmer`、`swim_cap`、`vessel` 或释放用的 `null`。同目标需求共享一个请求；不同 owner 的冲突目标拒绝且不修改原请求。调用方只可释放已停止模块的需求，不得抢占活动控制模块。云台模型进程由自己的会话管理，不由本任务服务启动。

- `GET /api/perception/task`：仅板端 loopback；返回 `{success:true,data:{schema_version,request_id,generation,target_type,model_id,owners,requested_at_ms}}`。`model_id` 来自服务端模型注册表，是本次期望版本；`target_type:null` 表示立即停止上一目标的检测与发布。
- `POST /api/perception/task/ack`：仅板端 loopback；回执必须包含当前 `request_id`、`generation`、`target_type`，以及 `sensor_id`、`stream_epoch`、`model_id`、`state`。先发 `loading`，实际上游加载并预热成功后发 `ready`；失败发 `error` 与简短 `reason`，例如 `model_not_configured`。尚未获得模型时 `model_id` 可以为空，`ready` 时必须是实际模型 ID，且必须与任务要求的版本一致。
- 切换目标或最后一个 owner 释放时生成新的请求 UUID 和代次，并立即清空双目缓存。旧回执、旧代次、错误目标/模型/生产者、任务开始前采集的帧均不接受。`stream_epoch` 标识 worker 进程，重启须更新；旧 worker 不可恢复就绪。
- 在线观测必须带 `task_request_id`、`task_generation`；与 ready 回执的目标、模型、sensor 和 epoch 完全相同。观测序号与采集时刻仍需单调，不得因任务切换重置采集时间。
- `task.desired_target` 是已选择目标；`loaded_target` 只来自实际 ready 回执；`ready` / `observation_ready` 还需要当前任务的新鲜观测。`no_target` 可以证明模型流在线，但 `position_ready` 为 false。`state` 为 `idle/requested/loading/awaiting_data/ready/error`。控制启动仍须检查有效位置，不能把“已选择”当作可运动。

在线接入命令（上游程序由实际双目实现提供）：

```sh
node scripts/stereo_observation_producer.mjs --task-server http://127.0.0.1:3000 \
  --calibration measured-calibration.json --sensor stereo-front \
  --upstream python3 --upstream-arg actual_stereo_worker.py
```

桥接器只启动一个上游进程，每 250ms 轮询任务。上游 stdin 接收 `type:'task'` 加任务字段，必须停止旧模型、只加载当前选择的模型类别；stdout 按行返回 JSON，日志写 stderr。上游每条回执/观测显式回传 `request_id/generation/target_type/model_id`，桥接器不会给旧结果自动改标签：

```json
{"type":"ack","request_id":"当前请求UUID","generation":1,"target_type":"swim_cap","model_id":"pink_cap_v1","state":"loading"}
{"type":"ack","request_id":"当前请求UUID","generation":1,"target_type":"swim_cap","model_id":"pink_cap_v1","state":"ready"}
{"type":"observation","request_id":"当前请求UUID","generation":1,"target_type":"swim_cap","model_id":"pink_cap_v1","captured_at_ms":1796083200123,"frame_id":"left/f32","status":"detected","image":{"width":1280,"height":720,"bbox_xyxy_px":[600,200,650,250]},"model_confidence":0.8,"depth_valid":true,"xyz_camera_m":[1,0.2,5]}
```

以上时间和请求值仅示意，不能实时重放。桥接器保留采集时间与帧 ID，生成生产者 epoch 和单调序号，并在发布前执行公共校验。轮询期间收到的旧任务结果直接丢弃。缺少真实双目上游或船体模型时应报告未配置，不生成占位检测。直接实现 HTTP 的生产者可以不使用桥接器，但必须遵守同一任务握手。

## 数据包

下例只说明字段；时间是历史示例，不可作为实时测量重放：

```json
{
  "schema_version": 1,
  "sensor_id": "stereo-main",
  "source": "stereo",
  "target_type": "swim_cap",
  "model_id": "pink_cap_v1",
  "task_request_id": "current-request-uuid",
  "task_generation": 1,
  "stream_epoch": "boot-20261201-a",
  "sequence": 32,
  "captured_at_ms": 1796083200123,
  "frame_id": "boot-20261201-a/f32",
  "status": "detected",
  "image": { "width": 1280, "height": 720, "bbox_xyxy_px": [600, 200, 650, 250] },
  "model_confidence": 0.8,
  "selection_score": 3.4,
  "position": {
    "valid": true,
    "frame": "body_frd",
    "forward_m": 5,
    "right_m": 1,
    "down_m": 0.2,
    "calibration_id": "stereo-extrinsic-v1"
  },
  "diagnostics": { "frame": "camera_optical_rdf", "xyz_camera_m": [1, 0.2, 5], "depth_m": 5 }
}
```

| 字段 | 约束与来源 |
| --- | --- |
| `schema_version` | 固定为 1 |
| `sensor_id` | 稳定传感器 ID；重启不要改 ID，改 `stream_epoch` |
| `source` | `mono` 或 `stereo`；双目二维可见但深度无效时仍为 `stereo` |
| `target_type` | `swimmer`、`swim_cap` 或 `vessel`；在线双目只接受当前任务选择的一种类别 |
| `model_id` | 实际使用的模型版本，例如 `pink_cap_v1`；不代表这个版本已在板端验收 |
| `task_request_id/task_generation` | 在线双目必须对应当前任务和 ready 回执；单目不依赖双目任务 |
| `stream_epoch` | 每次流/生产者启动生成新 ID，同一运行周期固定；旧 epoch 不可重放 |
| `sequence` | 当前 epoch 的非负安全整数，严格递增；丢帧可以跳号 |
| `captured_at_ms` | 帧采集时刻，板端 epoch 毫秒，可带小数；不是检测完成/上传时间。外部设备的时钟须在适配层转换到板端时钟，并保留同步误差监测 |
| `frame_id` | 与图像帧一致的稳定关联 ID，允许 `epoch/f32`，最多 256 字符；不是路径，不允许 `..` 段 |
| `status` | 当前帧 `detected` 或 `no_target`；原模型交付 `cap` 映射为 `detected`，`NA` 映射为 `no_target` |
| `image.width/height` | 当前观测对应的原图或校正图尺寸，正整数 ≤16384；双目应明确采用左目校正图，检测框及深度必须来自同一同步帧 |
| `image.bbox_xyxy_px` | 当前选定的唯一候选框 `[x1,y1,x2,y2]`，原图像素，左上原点，边界内且面积大于 0；无目标时 `null` |
| `model_confidence` | 实际检测分数，有限数值 `[0,1]`；无目标时 `null` |
| `selection_score` | 可选、有限排序诊断值；可能超过 1，禁止拿它作模型置信度 |
| `position` | `mono` 必须 `null`；`stereo` 只能是下述标定坐标对象或 `null` |
| `diagnostics` | 可选，双目相机光学坐标诊断；不会转换成控制坐标 |
| `stream_path` | 可选同源引用 `/api/perception/streams/<id>`；此服务不会拉取或提供视频，该 URL 必须由图像服务另外实现。不要靠这个字段推断画面可用 |

除 `frame_id` 外，各 ID 为 1–128 字符，以字母或数字开头，后续允许字母、数字、`_ . : -`。每个源/目标通道只允许一个新鲜生产者，双目还绑定当前任务的 worker，防止不同镜头或旧模型交替覆盖控制数据。生产者/重启历史有容量保护，部署时使用稳定 ID。

## 坐标与失效语义

`body_frd` 的原点是控制端约定的船体基准点，X 向船首、Y 向右舷、Z 向下，单位米；标定必须包含双目内参、左右外参以及相机到船体的安装外参。若相机装在运动云台上，必须使用同一采集时刻的云台姿态完成变换。`calibration_id` 标识实际生效的标定版本，字符串存在只完成接口校验，不能代替实物标定验收。

`position.valid=true` 时必须同时包含有限的 `forward_m/right_m/down_m`、`frame:'body_frd'` 和非空 `calibration_id`；默认总距离不超过 100m，水平距离必须大于 0。相机光学坐标仅能进入 `diagnostics`：`camera_optical_rdf` 为 X 右、Y 下、Z 前，`xyz_camera_m=[right,down,forward]`，Z 与 `depth_m` 必须为正数。不能将光学 XYZ 直接标为船体 XYZ。

检测到了目标但没有有效深度、标定或姿态时，仍发布 `status:'detected'`、真实二维框和分数，`position:null`。控制端可显示二维检测，但不能把它作为双目距离进行运动。也接受 `position:{valid:false}` 且无任何数值坐标，并规范为 `null`。无目标必须同时清空框、分数、位置和诊断，不能复用上一帧坐标。

默认数据有效期 500ms，允许未来偏差最多 50ms。相同生产者的采集时间必须严格增加；相同 epoch 的序号也必须严格增加。新 epoch 允许从 0 重新计数，但时间必须更新且不能返回已经退出的 epoch。接收时间不能覆盖采集时间。拒绝包不会刷新缓存；客户端应处理非 2xx，控制端仍按原采集时间过期。

接口状态码：400 字段/坐标格式错误；403 非板端生产者；409 乱序、重放或新鲜通道占用；422 帧超时/未来时间；429 生产者/epoch 历史达到保护上限。HTTP 成功返回中补充 `received_at_ms`、`depth_valid`；`depth_valid` 只由有效的船体坐标推导。

## 双目适配器接入顺序

1. 采集并时间同步左右图；给观测和对应左目校正图分配同一 `frame_id`、`stream_epoch`、采集时刻。
2. 调用所选 L1 模型，执行所需预处理/NMS/坐标恢复，选择当前帧测量目标。
3. 对同一目标计算深度与质量判定；依据有效标定和采集时刻姿态转为船体 FRD；失败时只发二维框。
4. 通过板端接口提交；目标消失时显式发布 `no_target`，流关闭时使通道失效。
5. 独立验证左右时间同步、米制尺度、FRD 正负方向及相机安装外参，然后做控制端的台架/限速实物验收。当前 PT 交付物不包含这些双目步骤的实现或验收证据。

接口代码可用 `node --test test/perception_service.test.mjs` 验证格式、超时、重放、失效与隔离行为；测试通过不代表相机或电机已经完成物理验收。
