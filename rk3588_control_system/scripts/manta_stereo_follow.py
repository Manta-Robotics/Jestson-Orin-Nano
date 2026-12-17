"""MANTA 双目跟随。逐帧输出控制建议；调用方负责武装、指令发送和独立看门狗。"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from math import atan2, degrees, exp, hypot, isfinite
from typing import Sequence

import cv2
import numpy as np


Box = tuple[float, float, float, float]
_RDF_TO_FRD = ((0., 0., 1.), (1., 0., 0.), (0., 1., 0.))


class State(str, Enum):
    SEARCHING = "SEARCHING"
    TRACKING = "TRACKING"
    COASTING = "COASTING"
    RECOVERING = "RECOVERING"


@dataclass(frozen=True)
class FollowConfig:
    detector_stride: int = 3
    strong_confidence: float = 0.72
    weak_confidence: float = 0.25
    coast_seconds: float = 0.40
    recovery_frames: int = 3
    follow_distance_m: float = 0.50
    stop_distance_m: float = 0.30
    distance_deadzone_m: float = 0.08
    angle_deadzone_deg: float = 3.0
    position_filter_seconds: float = 0.15
    max_depth_m: float = 15.0
    speed_gain: float = 0.65
    steering_gain: float = 0.65
    max_speed_mps: float = 0.22
    max_steering_deg: float = 20.0
    acceleration_mps2: float = 0.45
    steering_rate_deg_s: float = 45.0
    max_rate_step_s: float = 0.10

    def __post_init__(self):
        if self.detector_stride < 1 or self.recovery_frames < 2:
            raise ValueError("检测间隔至少 1 帧，重捕确认至少 2 帧")
        if not 0 <= self.weak_confidence <= self.strong_confidence <= 1:
            raise ValueError("无效的置信度阈值")
        values = (
            self.coast_seconds, self.stop_distance_m, self.distance_deadzone_m,
            self.angle_deadzone_deg, self.position_filter_seconds, self.speed_gain,
            self.steering_gain, self.max_speed_mps, self.max_steering_deg,
            self.acceleration_mps2, self.steering_rate_deg_s, self.max_rate_step_s,
        )
        if not all(isfinite(v) and v > 0 for v in values):
            raise ValueError("时间、距离、增益和限幅参数必须为有限正数")
        if not self.stop_distance_m < self.follow_distance_m < self.max_depth_m < float("inf"):
            raise ValueError("停车距离、跟随距离、最大深度必须依次递增")


@dataclass(frozen=True)
class Detection:
    # xyxy 使用校正后左目图像的像素坐标，右下边界不包含在内。
    bbox_xyxy: Box
    confidence: float


@dataclass(frozen=True)
class CameraModel:
    """内参对应输入图像尺寸。带安装偏角时使用实测的 RDF→船体 FRD 外参。"""

    fx: float
    fy: float
    cx: float
    cy: float
    rotation: tuple[tuple[float, ...], ...] = _RDF_TO_FRD
    translation_m: tuple[float, float, float] = (0., 0., 0.)

    def __post_init__(self):
        if not all(map(isfinite, (self.fx, self.fy, self.cx, self.cy))) or min(self.fx, self.fy) <= 0:
            raise ValueError("相机内参必须有限，且焦距为正")
        r, t = np.asarray(self.rotation, dtype=float), np.asarray(self.translation_m, dtype=float)
        if (r.shape != (3, 3) or t.shape != (3,) or not np.isfinite(r).all()
                or not np.isfinite(t).all() or not np.allclose(r @ r.T, np.eye(3), atol=1e-4)
                or not np.isclose(np.linalg.det(r), 1., atol=1e-4)):
            raise ValueError("RDF→FRD 外参需要有效的旋转矩阵和三维平移")

    def project(self, u: float, v: float, depth_m: float) -> np.ndarray:
        rdf = ((u - self.cx) * depth_m / self.fx, (v - self.cy) * depth_m / self.fy, depth_m)
        return np.asarray(self.rotation) @ rdf + self.translation_m


@dataclass(frozen=True)
class Position:
    forward_m: float
    right_m: float
    down_m: float


@dataclass(frozen=True)
class Motion:
    speed_mps: float = 0.0
    steering_deg: float = 0.0  # 向右为正，输出为期望转向量而非飞控姿态角。


@dataclass(frozen=True)
class FollowOutput:
    state: State
    motion: Motion
    request_disarm: bool
    position: Position | None = None
    position_source: str | None = None  # detection 或 optical_flow，与置信度证据有别。
    bbox_xyxy: Box | None = None
    confirmations: int = 0


def depth_from_disparity(
    disparity_px: np.ndarray,
    focal_px: float,
    baseline_m: float,
    *,
    right_disparity_px: np.ndarray | None = None,
    consistency_px: float = 1.5,
) -> np.ndarray:
    """对校正到相同横向主点的双目计算 Z=fB/d。视差单位是像素，OpenCV 定点值先除 16。

    可输入右目有符号视差（正常匹配为负），剔除左右不一致的像素。无效深度返回 0。
    """
    left = np.asarray(disparity_px, dtype=np.float32)
    if (left.ndim != 2 or not all(isfinite(v) and v > 0 for v in (focal_px, baseline_m))
            or not isfinite(consistency_px) or consistency_px < 0):
        raise ValueError("视差需要单通道，焦距和基线需要有限正值")
    valid = np.isfinite(left) & (left > 0)
    if right_disparity_px is not None:
        right = np.asarray(right_disparity_px, dtype=np.float32)
        if left.shape != right.shape:
            raise ValueError("左右视差图尺寸不同")
        rows, cols = np.nonzero(valid)
        mapped = np.rint(cols - left[rows, cols])
        in_bounds = (mapped >= 0) & (mapped < left.shape[1])
        rows, cols = rows[in_bounds], cols[in_bounds]
        other = right[rows, mapped[in_bounds].astype(np.intp)]
        valid.fill(False)
        valid[rows, cols] = (other < 0) & (np.abs(left[rows, cols] + other) <= consistency_px)
    depth = np.zeros(left.shape, dtype=np.float32)
    np.divide(focal_px * baseline_m, left, out=depth, where=valid)
    return depth


def _center(box: Box) -> tuple[float, float]:
    return (box[0] + box[2]) / 2., (box[1] + box[3]) / 2.


def _area(box: Box) -> float:
    return (box[2] - box[0]) * (box[3] - box[1])


def _iou(a: Box, b: Box) -> float:
    overlap = max(0., min(a[2], b[2]) - max(a[0], b[0])) * max(0., min(a[3], b[3]) - max(a[1], b[1]))
    return overlap / (_area(a) + _area(b) - overlap)


def _clip_box(box: Box, shape: tuple[int, int]) -> Box | None:
    h, w = shape
    a, b, c, d = box
    if not all(map(isfinite, box)):
        return None
    clipped = (max(0., a), max(0., b), min(float(w), c), min(float(h), d))
    return clipped if clipped[2] - clipped[0] >= 8 and clipped[3] - clipped[1] >= 8 else None


def _match_score(box: Box, reference: Box) -> float | None:
    # 先用几何门限挡住明显不相关的框，再按重叠和中心距离排序。
    size_ratio = _area(box) / _area(reference)
    diagonal = hypot(reference[2] - reference[0], reference[3] - reference[1])
    u, v = _center(box)
    ru, rv = _center(reference)
    offset = hypot(u - ru, v - rv) / diagonal
    overlap = _iou(box, reference)
    if not .55 <= size_ratio <= 1.8 or (overlap < .25 and offset > .30):
        return None
    return overlap - offset


class StereoFollower:
    """逐帧调用 `update`。漏帧时由独立控制循环调用 `tick`，两者使用同一个单调时钟。"""

    def __init__(self, camera: CameraModel, config: FollowConfig | None = None):
        self.camera = camera
        self.config = config or FollowConfig()
        self.reset()

    def reset(self) -> None:
        self.state = State.SEARCHING
        self._frame_index = -1
        self._last_detector_frame = -1
        self._last_frame_time: float | None = None
        self._last_confirmed_time: float | None = None
        self._gray: np.ndarray | None = None
        self._points: np.ndarray | None = None
        self._box: Box | None = None
        self._filtered: np.ndarray | None = None
        self._confirmations = 0
        self._motion = Motion()
        self._coast_motion = Motion()
        self._disarm = False

    @property
    def detector_due(self) -> bool:
        """跟踪时每隔 N 帧，搜索、过渡和重捕时逐帧尝试检测。"""
        return (self.state != State.TRACKING
                or self._frame_index + 1 - self._last_detector_frame >= self.config.detector_stride)

    def _output(self, motion: Motion = Motion(), position=None, source=None) -> FollowOutput:
        self._motion = motion
        return FollowOutput(self.state, motion, self._disarm, position, source, self._box, self._confirmations)

    def _lose(self) -> FollowOutput:
        old_time = self._last_frame_time
        disarm = self._disarm or self.state != State.SEARCHING
        self.reset()
        self._last_frame_time = old_time
        self._disarm = disarm
        return self._output()

    def _expired(self, now: float) -> bool:
        return (self._last_confirmed_time is not None
                and now - self._last_confirmed_time >= self.config.coast_seconds)

    def tick(self, *, timestamp_s: float) -> FollowOutput:
        """抓帧或传输中断时立即建议零输出，到期要求解除武装。"""
        if not isfinite(timestamp_s) or self._last_frame_time is not None and timestamp_s < self._last_frame_time:
            return self._lose()
        if self._expired(timestamp_s):
            return self._lose()
        if self.state != State.SEARCHING:
            self._enter_coast()
            # 没有新图像，清除运动惯性，避免下一帧恢复时产生无依据的推进。
            self._coast_motion = Motion()
        return self._output()

    @staticmethod
    def _features(gray: np.ndarray, box: Box) -> np.ndarray | None:
        x1, y1, x2, y2 = map(int, box)
        mx, my = max(1, (x2 - x1) // 10), max(1, (y2 - y1) // 10)
        mask = np.zeros_like(gray)
        mask[y1 + my:y2 - my, x1 + mx:x2 - mx] = 255
        return cv2.goodFeaturesToTrack(gray, 50, .015, 4, mask=mask)

    def _flow(self, gray: np.ndarray) -> tuple[Box | None, np.ndarray | None]:
        points, previous, box = self._points, self._gray, self._box
        if points is None or len(points) < 5 or previous is None or previous.shape != gray.shape or box is None:
            return None, None
        nxt, status, _ = cv2.calcOpticalFlowPyrLK(previous, gray, points, None, winSize=(15, 15), maxLevel=2)
        if nxt is None or status is None:
            return None, None
        usable = status.ravel().astype(bool) & np.isfinite(nxt).all(axis=(1, 2))
        old, new = points[usable], nxt[usable]
        if len(new) < 5:
            return None, None
        back, back_status, _ = cv2.calcOpticalFlowPyrLK(gray, previous, new, None, winSize=(15, 15), maxLevel=2)
        if back is None or back_status is None:
            return None, None
        forward = (new - old).reshape(-1, 2)
        good = back_status.ravel().astype(bool) & (np.linalg.norm((back - old).reshape(-1, 2), axis=1) <= 1.5)
        if np.count_nonzero(good) < 5:
            return None, None
        delta = np.median(forward[good], axis=0)
        good &= np.linalg.norm(forward - delta, axis=1) <= 3.
        if np.count_nonzero(good) < max(5, len(points) * .50):
            return None, None
        dx, dy = map(float, delta)
        if hypot(dx, dy) > .45 * hypot(box[2] - box[0], box[3] - box[1]):
            return None, None
        return _clip_box((box[0] + dx, box[1] + dy, box[2] + dx, box[3] + dy), gray.shape), new[good]

    def _measure(self, box: Box | None, depth: np.ndarray | None, elapsed: float) -> np.ndarray | None:
        if box is None or depth is None:
            return None
        # 内缩 ROI，使用中值抑制边界背景，并检查深度支持量和离散程度。
        x1, y1, x2, y2 = box
        mx, my = .20 * (x2 - x1), .20 * (y2 - y1)
        region = depth[int(y1 + my):int(y2 - my), int(x1 + mx):int(x2 - mx)]
        pixels = region[np.isfinite(region) & (region >= .10) & (region <= self.config.max_depth_m)]
        if pixels.size < max(6, region.size * .25):
            return None
        z = float(np.median(pixels))
        if np.median(np.abs(pixels - z)) > max(.10, .16 * z):
            return None
        point = self.camera.project(*_center(box), z)
        if point[0] <= 0 or (self._filtered is not None
                and np.linalg.norm(point - self._filtered) > .35 + 2.5 * elapsed):
            return None
        return point

    def _smooth(self, point: np.ndarray, dt: float) -> Position:
        if self._filtered is None:
            self._filtered = point.copy()
        else:
            blend = 1. - exp(-dt / self.config.position_filter_seconds)
            self._filtered += blend * (point - self._filtered)
        return Position(*map(float, self._filtered))

    def _candidates(self, detections, shape, reference):
        ranked = []
        for detection in detections:
            score = detection.confidence
            box = _clip_box(detection.bbox_xyxy, shape)
            if box is None or not self.config.weak_confidence <= score <= 1:
                continue
            association = 0. if reference is None else _match_score(box, reference)
            if association is not None:
                ranked.append((association + .15 * score, score, box))
        return sorted(ranked, reverse=True)

    def _enter_coast(self) -> None:
        if self.state == State.TRACKING:
            self._coast_motion = self._motion
        self.state = State.COASTING
        self._confirmations = 0

    def _limited(self, target: Motion, previous: Motion, dt: float) -> Motion:
        c = self.config
        dt = min(dt, c.max_rate_step_s)
        speed = float(np.clip(previous.speed_mps, 0., c.max_speed_mps))
        steer = float(np.clip(previous.steering_deg, -c.max_steering_deg, c.max_steering_deg))
        return Motion(
            speed + float(np.clip(target.speed_mps - speed, -c.acceleration_mps2 * dt, c.acceleration_mps2 * dt)),
            steer + float(np.clip(target.steering_deg - steer, -c.steering_rate_deg_s * dt, c.steering_rate_deg_s * dt)),
        )

    def _command(self, position: Position | None, now: float, dt: float, previous: Motion) -> Motion:
        c = self.config
        # 缺少可信三维、距离太近、搜索和超时属于停车路径，不让斜率限制延长推进。
        if position is None or self.state == State.SEARCHING:
            return Motion()
        distance = hypot(position.forward_m, position.right_m)
        if distance <= c.stop_distance_m:
            return Motion()
        if self.state in (State.COASTING, State.RECOVERING):
            remaining = max(0., 1. - (now - self._last_confirmed_time) / c.coast_seconds)
            # 过渡中只收回此前指令，禁止被弱框重新加速或改变转向符号。
            steering = previous.steering_deg
            decaying = Motion(min(previous.speed_mps, self._coast_motion.speed_mps * remaining),
                              float(np.clip(self._coast_motion.steering_deg * remaining,
                                            min(0., steering), max(0., steering))))
            return self._limited(decaying, previous, dt)
        error = distance - c.follow_distance_m
        bearing = degrees(atan2(position.right_m, position.forward_m))
        speed = min(c.max_speed_mps, c.speed_gain * max(0., error - c.distance_deadzone_m))
        steer = 0. if abs(bearing) <= c.angle_deadzone_deg else c.steering_gain * bearing
        steer = float(np.clip(steer, -c.max_steering_deg, c.max_steering_deg))
        return self._limited(Motion(speed, steer), previous, dt)

    def update(
        self,
        image: np.ndarray,
        depth_m: np.ndarray | None,
        detections: Sequence[Detection] | None,
        *,
        timestamp_s: float,
        previous_motion: Motion | None = None,
    ) -> FollowOutput:
        """输入校正的左目 BGR/灰度和同帧深度（米）。None=跳过检测，[]=检测过但无目标。"""
        if not isfinite(timestamp_s) or self._last_frame_time is not None and timestamp_s <= self._last_frame_time:
            return self._lose()
        dt = 0. if self._last_frame_time is None else timestamp_s - self._last_frame_time
        self._last_frame_time = timestamp_s
        if self._expired(timestamp_s):
            return self._lose()
        if image.dtype != np.uint8 or image.ndim not in (2, 3) or min(image.shape[:2]) < 8:
            return self._lose()
        if image.ndim == 3 and image.shape[2] != 3:
            return self._lose()
        gray = image.copy() if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if depth_m is not None and (depth_m.shape != gray.shape or depth_m.dtype.kind not in "fiu"):
            return self._lose()
        previous = previous_motion if previous_motion is not None else self._motion
        if not all(map(isfinite, (previous.speed_mps, previous.steering_deg))):
            return self._lose()
        previous = Motion(max(0., previous.speed_mps), previous.steering_deg)
        self._frame_index += 1
        flow_box, flow_points = self._flow(gray)
        ranked = self._candidates(detections or (), gray.shape, flow_box or self._box)
        if detections is not None:
            self._last_detector_frame = self._frame_index
        age = 0. if self._last_confirmed_time is None else timestamp_s - self._last_confirmed_time
        box = point = source = None
        for _, score, candidate in ranked:
            if score >= self.config.strong_confidence:
                point = self._measure(candidate, depth_m, age)
                if point is not None:
                    box, source = candidate, "detection"
                    break
        if source == "detection":
            if self.state in (State.COASTING, State.RECOVERING):
                self.state = State.RECOVERING
                self._confirmations += 1
            if self.state != State.RECOVERING or self._confirmations >= self.config.recovery_frames:
                self.state = State.TRACKING
                self._last_confirmed_time = timestamp_s
                self._confirmations = 0
                self._disarm = False
            self._box, self._points = box, self._features(gray, box)
        elif self.state != State.SEARCHING:
            # 弱框只能辅助已有光流轨迹。一次真正的漏检进入 COASTING，主动跳帧可继续 TRACKING。
            if flow_box is not None:
                for _, score, weak in ranked:
                    if score < self.config.strong_confidence and _iou(flow_box, weak) >= .45:
                        flow_box = tuple(.75 * a + .25 * b for a, b in zip(flow_box, weak))
                        break
                point = self._measure(flow_box, depth_m, age)
                if point is not None:
                    source = "optical_flow"
            self._box, self._points = flow_box or self._box, flow_points if flow_box is not None else None
            if detections is not None or point is None or self.state == State.RECOVERING:
                self._enter_coast()
        self._gray = gray if self.state != State.SEARCHING else None
        position = self._smooth(point, dt) if point is not None else None
        # 用原始测距触发近距离停车，防止滤波延迟把近障碍过滤掉。
        target = self._command(position, timestamp_s, dt, previous)
        if point is not None and hypot(point[0], point[1]) <= self.config.stop_distance_m:
            target = Motion()
        return self._output(target, position, source)
