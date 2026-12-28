#!/usr/bin/env python3
import argparse
import json
import math
import sys
import time
from urllib.request import Request, build_opener, ProxyHandler
from uuid import uuid4

import cv2
import numpy as np


EYE_SIZE = (1280, 720)
WORK_SIZE = (640, 360)
SENSOR_ID = 'stereo-front'
DEFAULT_DEVICE = '/dev/v4l/by-id/usb-USB_Camera_USB_Camera-video-index0'


class StereoProbe:
    work_size = WORK_SIZE

    def __init__(self, calibration, work_size=WORK_SIZE):
        self.work_size = work_size
        with np.load(calibration, allow_pickle=False) as data:
            left_k, left_d, right_k, right_d, rotation, translation = (
                data[key] for key in ('kl', 'dl', 'kr', 'dr', 'r', 't')
            )
        self.rotation, right_rotation, _, right_proj, _ = cv2.fisheye.stereoRectify(
            left_k, left_d, right_k, right_d, EYE_SIZE, rotation, translation * 0.001,
            flags=cv2.CALIB_ZERO_DISPARITY, newImageSize=self.work_size, balance=0.0,
        )
        self.baseline = -right_proj[0, 3] / right_proj[0, 0]
        self.focal = (left_k[0, 0] + right_k[0, 0]) * self.work_size[0] / (2 * EYE_SIZE[0])
        # Use a common projection whose center points along the original left optical axis.
        self.center = np.array(self.work_size) / 2 - self.focal * self.rotation[:2, 2] / self.rotation[2, 2]
        projection = np.array([[self.focal, 0, self.center[0]], [0, self.focal, self.center[1]], [0, 0, 1]])
        self.left_maps = cv2.fisheye.initUndistortRectifyMap(
            left_k, left_d, self.rotation, projection, self.work_size, cv2.CV_16SC2,
        )
        self.right_maps = cv2.fisheye.initUndistortRectifyMap(
            right_k, right_d, right_rotation, projection, self.work_size, cv2.CV_16SC2,
        )
        max_disparity = math.ceil(self.focal * self.baseline / 0.25 / 16) * 16
        if not 0 < max_disparity < self.work_size[0] // 2:
            raise ValueError('Expected a calibrated horizontal stereo pair with positive left disparity')
        self.num_disparities = max(16, max_disparity)
        self.left_matcher = self.matcher(0)
        self.right_matcher = self.matcher(-self.num_disparities + 1)
        self._gpu_pipeline = None
        self._gpu_disabled = False
        center_x, center_y = (size // 2 for size in self.work_size)
        radius = round(40 * self.work_size[0] / WORK_SIZE[0])
        self.rows, self.columns = np.mgrid[center_y-radius:center_y+radius+1, center_x-radius:center_x+radius+1]

    def matcher(self, min_disparity):
        return cv2.StereoSGBM_create(
            minDisparity=min_disparity, numDisparities=self.num_disparities, blockSize=5,
            P1=200, P2=800, disp12MaxDiff=1, uniquenessRatio=12, speckleWindowSize=50,
            speckleRange=2, preFilterCap=31, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
        )

    def rectify_left(self, frame):
        pipeline = self._gpu()
        if pipeline is not None and pipeline.gpu is not None:
            return pipeline.rectify_left(frame)
        return self.rectify_left_cpu(frame)

    def rectify_left_cpu(self, frame):
        return cv2.remap(frame[:, :EYE_SIZE[0]], *self.left_maps, cv2.INTER_LINEAR)

    def disparities(self, frame):
        pipeline = self._gpu()
        if pipeline is not None and pipeline.gpu is not None:
            try:
                _, pending = pipeline.start(frame, False)
                return pending.result()
            except (OSError, ValueError, RuntimeError) as exc:
                self._gpu_disabled = True
                print(f'Stereo GPU disparity unavailable, CPU SGBM fallback: {exc}',
                      file=sys.stderr, flush=True)
        return self.disparities_cpu(frame)

    def disparities_cpu(self, frame):
        left_raw, right_raw = np.hsplit(frame, 2)
        left = cv2.remap(cv2.cvtColor(left_raw, cv2.COLOR_BGR2GRAY), *self.left_maps, cv2.INTER_LINEAR)
        right = cv2.remap(cv2.cvtColor(right_raw, cv2.COLOR_BGR2GRAY), *self.right_maps, cv2.INTER_LINEAR)
        return self.left_matcher.compute(left, right) / 16.0, self.right_matcher.compute(right, left) / 16.0

    def _gpu(self):
        if self._gpu_disabled:
            return None
        if self._gpu_pipeline is None:
            try:
                from manta_cuda import StereoPipeline
                self._gpu_pipeline = StereoPipeline(self, self)
                if self._gpu_pipeline.gpu is None:
                    self._gpu_disabled = True
            except (ImportError, OSError, AttributeError, ValueError, RuntimeError) as exc:
                self._gpu_disabled = True
                print(f'Stereo GPU setup unavailable, CPU SGBM fallback: {exc}',
                      file=sys.stderr, flush=True)
        return self._gpu_pipeline

    def measure_disparities(self, left_disparity, right_disparity, region=None):
        rows, columns = region if region is not None else (self.rows, self.columns)
        disparities = left_disparity[rows, columns]
        right_columns = np.rint(columns - disparities).astype(int)
        pixel_scale = self.work_size[0] / WORK_SIZE[0]
        matches = (right_columns >= 0) & (right_columns < self.work_size[0]) & (disparities > 0.5 * pixel_scale)
        rows, columns, disparities, right_columns = (
            values[matches] for values in (rows, columns, disparities, right_columns)
        )
        matches = np.abs(disparities + right_disparity[rows, right_columns]) <= pixel_scale
        rows, columns, disparities = (values[matches] for values in (rows, columns, disparities))
        if len(disparities) < 80:
            return None

        rays = np.column_stack((columns - self.center[0], rows - self.center[1], np.full(len(rows), self.focal)))
        rectified_xyz = rays * (self.baseline / disparities[:, None])
        camera_xyz = rectified_xyz @ self.rotation
        ranges = np.linalg.norm(camera_xyz, axis=1)
        # Clipping to the search limit cannot distinguish a close hull from a still closer one.
        # Keep those matches in the denominator so a patch of background cannot validate the box.
        required_support = max(80, math.ceil(len(ranges) * 0.65))
        in_range = ((disparities < self.num_disparities - 1) & np.isfinite(ranges)
                    & (ranges >= 0.25) & (ranges <= 5) & (camera_xyz[:, 2] > 0))
        if np.count_nonzero(in_range) < required_support:
            return None
        ranges, camera_xyz = ranges[in_range], camera_xyz[in_range]
        median_range = np.median(ranges)
        consistent = np.abs(ranges - median_range) <= max(0.08, median_range * 0.08)
        if np.count_nonzero(consistent) < required_support:
            return None
        return np.median(camera_xyz[consistent], axis=0).tolist()

    def measure(self, frame):
        return self.measure_disparities(*self.disparities(frame))


def open_camera(device):
    camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not camera.isOpened():
        camera.release()
        raise RuntimeError(f'Cannot open {device}')
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, EYE_SIZE[0] * 2)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, EYE_SIZE[1])
    camera.set(cv2.CAP_PROP_FPS, 30)
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return camera


def run(args):
    probe = StereoProbe(args.calibration)
    camera = open_camera(args.device)
    opener = build_opener(ProxyHandler({}))
    endpoint = f'http://127.0.0.1:{args.port}/api/perception/depth'
    epoch = str(uuid4())
    last_timestamp = 0
    failures = 0
    sequence = 0
    try:
        while args.frames is None or sequence < args.frames:
            ok, frame = camera.read()
            if not ok or frame.shape[:2] != (EYE_SIZE[1], EYE_SIZE[0] * 2):
                raise RuntimeError('Expected a fresh 2560×720 image from the stereo camera')
            frame_ms = camera.get(cv2.CAP_PROP_POS_MSEC)
            age_ms = time.monotonic_ns() / 1_000_000 - frame_ms
            if not 0 <= age_ms <= 500:
                raise RuntimeError('The camera did not deliver a fresh monotonic V4L2 frame timestamp')
            captured_at_ms = time.time_ns() / 1_000_000 - age_ms
            if captured_at_ms <= last_timestamp:
                continue
            last_timestamp = captured_at_ms
            xyz = probe.measure(frame)
            payload = {
                'sensor_id': SENSOR_ID, 'stream_epoch': epoch, 'sequence': sequence,
                'captured_at_ms': captured_at_ms, 'xyz_camera_m': xyz,
            }
            sequence += 1
            if args.frames is not None:
                print(json.dumps(payload), flush=True)
                continue
            request = Request(endpoint, json.dumps(payload).encode(), {'Content-Type': 'application/json'})
            try:
                with opener.open(request, timeout=0.4):
                    failures = 0
            except OSError as exc:
                failures += 1
                if failures == 1 or failures % 30 == 0:
                    print(f'Depth observation delivery: {exc}', file=sys.stderr, flush=True)
                time.sleep(0.1)
    finally:
        camera.release()


def main():
    parser = argparse.ArgumentParser(description='Publish a live center-region USB stereo depth measurement')
    parser.add_argument('--calibration', required=True)
    parser.add_argument('--device', default=DEFAULT_DEVICE)
    parser.add_argument('--port', type=int, default=3000)
    parser.add_argument('--frames', type=int, help='Print this many live samples locally for commissioning')
    args = parser.parse_args()
    cv2.setNumThreads(2)
    run(args)


if __name__ == '__main__':
    main()
