"""运行四状态示例，或使用 --jetson 在板端读取已有双目流并打印控制建议。"""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict, replace
import json
from pathlib import Path
import time

import cv2
import numpy as np

if __package__:
    from .manta_stereo_follow import CameraModel, Detection, FollowConfig, StereoFollower, depth_from_disparity
else:
    from manta_stereo_follow import CameraModel, Detection, FollowConfig, StereoFollower, depth_from_disparity


def show(output, **fields):
    print(json.dumps({**fields, **asdict(output)}, ensure_ascii=False), flush=True)


def example(config: FollowConfig):
    """用 25 FPS 合成图像演示跳帧、漏检、三帧重捕和超时停车。"""
    follower = StereoFollower(CameraModel(120., 120., 80., 60.), config)
    rng = np.random.default_rng(2026)
    texture = rng.integers(20, 230, (36, 46), dtype=np.uint8)
    last = None
    for index in range(37):
        # 实际程序在这里读取同一对同步的左目帧和深度，使用相机采集时间。
        x = 57 + index // 3
        image = np.zeros((120, 160), dtype=np.uint8)
        depth = np.zeros(image.shape, dtype=np.float32)
        image[42:78, x:x + 46] = texture
        if index < 30:
            depth[42:78, x:x + 46] = 1.15 + .025 * np.sin(index)
        detections = None
        if follower.detector_due:
            # 实际程序在这里调用现有 YOLO、RT-DETR 或 RTMDet，转换成 xyxy 和置信度。
            detections = ([] if 8 <= index <= 12 or index >= 24 else
                          [Detection((x, 42, x + 46, 78), .90)])
        output = follower.update(image, depth, detections, timestamp_s=index / 25.)
        if output.state != last:
            show(output, frame=index)
            last = output.state


def detection_for_preview(records, capture_ns: int, size: tuple[int, int]) -> list[Detection] | None:
    """按采集毫秒对齐本帧，缺记录与本帧已检测但无候选分别返回 None 和空列表。"""
    observation = records.get(round(capture_ns / 1e6))
    if observation is None:
        return None
    image = observation["image"]
    if (image["width"], image["height"]) != size:
        return None
    if observation["status"] != "detected":
        return []
    box, confidence = image.get("bbox_xyxy_px"), observation.get("model_confidence")
    return [Detection(tuple(box), confidence)] if box is not None and confidence is not None else []


def jetson(config: FollowConfig, seconds: float, root: Path):
    """按采集时刻配对 MANTA 同步预览与正式检测框，控制建议只输出到标准输出。"""
    from device_api import DeviceApiSession
    from stereo_depth_probe import EYE_SIZE, StereoProbe
    from stereo_vessel_worker import VESSEL_MIN_CONFIDENCE

    base = "http://127.0.0.1:3000"
    cv2.setNumThreads(2)
    # 同正式检测链路使用相同的校正图尺寸和强检测门槛，避免旁路验证漏掉已被正式链路接受的框。
    config = replace(config, strong_confidence=VESSEL_MIN_CONFIDENCE)
    probe = StereoProbe(root / "data/calibration/stereo-usb-1280x720.npz")
    mount = json.loads((root / "data/calibration/stereo-to-body.json").read_text(encoding="utf-8"))
    # 视差重投影先得到校正左目的 RDF；撤销校正旋转后，再使用实测安装外参变换到船体 FRD。
    rotation = np.asarray(mount["rotation_body_from_camera"]) @ probe.rotation.T
    camera = CameraModel(probe.focal, probe.focal, *probe.center, tuple(map(tuple, rotation)),
                         tuple(mount["translation_body_m"]))
    follower = StereoFollower(camera, config)
    with DeviceApiSession(base) as session:
        print(json.dumps({"mode": "jetson_read_only", "detector": "manta_perception",
                          "calibration": mount["calibration_id"], "detector_stride": config.detector_stride,
                          "strong_confidence": config.strong_confidence, "rectified_size": probe.work_size}),
              flush=True)
        def get(path):
            with session.open(base + path, timeout=.8) as response:
                return json.load(response)["data"]

        records = {}

        def collect(now_ms):
            for observation in get("/api/perception/state")["observations"]:
                if observation["source"] == "stereo" and observation["target_type"] == "vessel":
                    records[round(observation["captured_at_ms"])] = observation
            for key in tuple(records):
                if now_ms - key > 650:
                    del records[key]

        last_state, last_stamp, paired = None, None, 0
        output = None
        counts = Counter()
        measurements = Counter()
        peak_speed_mps = 0.0
        peak_steering_deg = 0.0
        unix_offset = time.time() - time.monotonic()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            status = get("/api/status")
            follow = status["uwbFollow"]
            if (status["telemetry"]["armed"] is not False or follow["active"] is not False
                    or follow.get("followRequested") or follow.get("autoResumePending")):
                raise SystemExit("实船已武装、跟随中或有待恢复请求，结束板端旁路验证")
            collect(time.time_ns() // 1_000_000)
            with session.open(base + "/api/stereo/preview.jpg", timeout=.5) as response:
                etag = response.headers.get("ETag", "")
                data = response.read(96 * 1024)
            capture_ns = int(etag.strip('"').split("-")[1]) if etag.startswith('"stereo-') else None
            stamp = capture_ns / 1e9 - unix_offset if capture_ns is not None else None
            now = time.monotonic()
            if stamp is None or stamp <= (last_stamp if last_stamp is not None else float("-inf")):
                if last_stamp is not None and now - last_stamp > .20:
                    output = follower.tick(timestamp_s=now)
                time.sleep(.025)
                continue
            last_stamp = stamp
            if not 0 <= now - stamp < config.coast_seconds:
                output = follower.tick(timestamp_s=now)
                continue
            pair = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            if pair is None:
                output = follower.tick(timestamp_s=now)
                continue
            pair = cv2.resize(pair, (EYE_SIZE[0] * 2, EYE_SIZE[1]))
            left = probe.rectify_left(pair)
            left_d, right_d = probe.disparities(pair)
            left_d[left_d >= probe.num_disparities - 1] = 0
            depth = depth_from_disparity(left_d, probe.focal, probe.baseline, right_disparity_px=right_d)
            detections = None
            if follower.detector_due:
                collect(time.time_ns() // 1_000_000)
                detections = detection_for_preview(records, capture_ns, probe.work_size)
                paired += detections is not None
            now = time.monotonic()
            output = (follower.update(left, depth, detections, timestamp_s=stamp)
                      if now - stamp < config.coast_seconds else follower.tick(timestamp_s=now))
            counts[output.state.value] += 1
            if output.position_source is not None:
                measurements[output.position_source] += 1
            peak_speed_mps = max(peak_speed_mps, output.motion.speed_mps)
            peak_steering_deg = max(peak_steering_deg, abs(output.motion.steering_deg))
            if output.state != last_state:
                show(output, frame=sum(counts.values()))
                last_state = output.state
        if output is not None:
            show(output, frames=sum(counts.values()), states=counts, paired_detection_frames=paired,
                 measurements=measurements, peak_speed_mps=peak_speed_mps, peak_abs_steering_deg=peak_steering_deg)
        return sum(counts.values()) > 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jetson", action="store_true", help="配对 Jetson 当前双目预览和正式船体检测框")
    parser.add_argument("--seconds", type=float, default=12.)
    parser.add_argument("--stride", type=int, default=3, help="TRACKING 时检测一次的最小帧间隔")
    args = parser.parse_args()
    if not 0. < args.seconds <= 120.:
        parser.error("--seconds 需要在 (0, 120] 范围内")
    config = FollowConfig(detector_stride=args.stride)
    if args.jetson:
        if not jetson(config, args.seconds, Path(__file__).resolve().parents[1]):
            raise SystemExit("板端验证窗口内没有可用的新双目帧")
    else:
        example(config)


if __name__ == "__main__":
    main()
