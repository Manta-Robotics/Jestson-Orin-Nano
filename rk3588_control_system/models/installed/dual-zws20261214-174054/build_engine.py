"""在目标 Jetson 的 TensorRT 8/10 环境生成带 Ultralytics 元数据的独立 FP16 引擎。"""
import hashlib, json, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent

def build():
    import tensorrt as trt
    import torch
    import cv2
    from ultralytics import YOLO
    dest = HERE / "vessel.engine"
    pending = HERE / "vessel.validating.engine"
    if dest.exists() or pending.exists():
        raise FileExistsError("请在新的空目录构建，保留以前的引擎。")
    report = json.loads((HERE/"export_check.json").read_text())
    meta = json.loads((HERE/"metadata.json").read_text())
    blob = (HERE/"vessel.onnx").read_bytes()
    if hashlib.sha256(blob).hexdigest() != report["onnx_sha256"]:
        raise ValueError("ONNX 文件校验失败")
    if not torch.cuda.is_available():
        raise RuntimeError("Jetson 环境的 PyTorch 尚未启用 CUDA")
    torch.cuda.set_device(0)
    log = trt.Logger(trt.Logger.WARNING)
    trt.init_libnvinfer_plugins(log, "")
    builder = trt.Builder(log)
    network = builder.create_network(1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))
    parser = trt.OnnxParser(network, log)
    if not parser.parse(blob):
        raise RuntimeError([str(parser.get_error(i)) for i in range(parser.num_errors)])
    if tuple(network.get_input(0).shape) != (1,3,640,640) or tuple(network.get_output(0).shape) != (1,5,8400):
        raise RuntimeError("模型输入输出与单类检测约定不符")
    cfg = builder.create_builder_config()
    if hasattr(cfg, "set_memory_pool_limit"):
        cfg.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 1 << 30)
    else:
        cfg.max_workspace_size = 1 << 30
    cfg.set_flag(trt.BuilderFlag.FP16)
    plan = builder.build_serialized_network(network, cfg)
    if plan is None:
        raise RuntimeError("TensorRT 构建失败")
    meta["args"]["half"] = True
    header = json.dumps(meta).encode("utf8")
    with pending.open("xb") as f:
        f.write(len(header).to_bytes(4,"little"))
        f.write(header)
        f.write(bytes(plan))
    del plan, cfg, parser, network, builder
    engine = YOLO(str(pending), task="detect")
    # 编译成功后，在与板端现有 worker 相同的预测入口校验类别、阈值及六张单眼图。
    outputs = []
    for ref in report["reference"]:
        im = cv2.imread(str(HERE/"sample"/ref["file"]))
        res = engine.predict(im, imgsz=640, rect=False, device="0", conf=.60, iou=.55, max_det=3, verbose=False)[0]
        boxes = res.boxes.data.cpu().tolist()
        if engine.names != {0:"vessel"} or bool(boxes) != (ref["conf"]>=.60):
            raise RuntimeError(("引擎校验未通过", ref["file"], engine.names, boxes))
        if boxes:
            x1,y1,x2,y2,conf,k = max(boxes, key=lambda b:b[4])
            xywh = [(x1+x2)/4, (y1+y2)/4+140, (x2-x1)/2, (y2-y1)/2]
            if k!=0 or max(abs(a-b) for a,b in zip(xywh,ref["xywh"]))>8 or abs(conf-ref["conf"])>.08:
                raise RuntimeError(("FP16 检测框与 ONNX 差异过大", ref["file"], boxes))
        outputs.append(dict(file=ref["file"],boxes=boxes))
    pending.rename(dest)
    result = dict(trt=trt.__version__,device=torch.cuda.get_device_name(0),
                  engine_sha256=hashlib.sha256(dest.read_bytes()).hexdigest(),samples=outputs)
    (HERE/"engine_check.json").write_text(json.dumps(result,indent=2))
    print(dest, result["engine_sha256"])

if __name__=="__main__":
    build()

