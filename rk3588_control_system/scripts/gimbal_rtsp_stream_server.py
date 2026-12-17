#!/usr/bin/env python3

import json
import os
import select
import subprocess
import threading
import time
from collections import deque
from email.utils import formatdate
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from socketserver import ThreadingMixIn
from urllib.parse import parse_qs, urlsplit

import cv2
import numpy as np
from media_alignment import FRAME_HEADERS, FrameClock, frame_headers

try:
    import av
except ImportError:
    av = None

PROJECT_DIR = Path(__file__).resolve().parents[1]
CONFIG_PATH = Path(os.environ.get('MANTA_CONFIG_FILE') or os.environ.get('MANTA_CONFIG_PATH')
                   or PROJECT_DIR / 'config' / 'system.config.json')
CONFIG = json.loads(CONFIG_PATH.read_text(encoding='utf-8'))
GIMBAL = CONFIG.get('gimbal', {}) if isinstance(CONFIG.get('gimbal', {}), dict) else {}
VIDEO = GIMBAL.get('video', {}) if isinstance(GIMBAL.get('video', {}), dict) else {}

PROXY_PORT = int(VIDEO.get('proxy_port', 8091))
PROXY_HOST = str(VIDEO.get('proxy_host', '127.0.0.1')).strip() or '127.0.0.1'
RTSP_INPUT = str(VIDEO.get('recognition_input', VIDEO.get('rtsp_input', VIDEO.get('input_url', '')))).strip()
ENV_INPUT = str(os.environ.get('GIMBAL_VIDEO_INPUT', '')).strip()
INPUT_URL = ENV_INPUT or RTSP_INPUT
RTSP_TRANSPORT = os.environ.get('GIMBAL_VIDEO_RTSP_TRANSPORT') or str(VIDEO.get('rtsp_transport', 'tcp'))
FRAME_FPS = int(VIDEO.get('fps', 25))
LOW_LATENCY = bool(VIDEO.get('low_latency', True))
VIDEO_ROTATION_DEG = int(VIDEO.get('rotation_deg', 0))
if VIDEO_ROTATION_DEG not in (0, 90, 180, 270):
    raise SystemExit('gimbal.video.rotation_deg must be 0, 90, 180, or 270')
FRAME_STALL_SECONDS = max(1.0, float(VIDEO.get('stall_reconnect_seconds', 2.0)))
FIRST_FRAME_TIMEOUT_SECONDS = max(FRAME_STALL_SECONDS, float(VIDEO.get('first_frame_timeout_seconds', 15.0)))
MOBILE_WIDTH = max(160, int(VIDEO.get('mobile_width', 960)))
MOBILE_HEIGHT = max(90, int(VIDEO.get('mobile_height', 540)))
MOBILE_FPS = min(5.0, max(1.0, float(VIDEO.get('mobile_fps', 12))))
MOBILE_JPEG_QUALITY = min(95, max(35, int(VIDEO.get('mobile_jpeg_quality', 68))))

if not INPUT_URL.lower().startswith('rtsp://'):
    raise SystemExit('gimbal video input must be an RTSP URL')

FRAME_LOCK = threading.Lock()
FRAME_CHANGED = threading.Condition(FRAME_LOCK)
FRAME_CACHE = {'timestamp': 0.0, 'bytes': b'', 'error': '', 'metadata': None}
FRAME_READY = threading.Event()
MOBILE_FRAME_CACHE = {'timestamp': 0.0, 'bytes': b'', 'metadata': None}
MOBILE_FRAME_READY = threading.Event()
MOBILE_INTERVAL_SECONDS = 1.0 / MOBILE_FPS
MOBILE_LAST_ENCODED_AT = 0.0
FRAME_HISTORY = deque(maxlen=24)
FRAME_SEQUENCE = 0
ALIGNMENT_ENABLED = av is not None and VIDEO.get('shared_frame_alignment', True) is not False


def clear_capture_frames(error: str) -> None:
    with FRAME_CHANGED:
        FRAME_CACHE.update(bytes=b'', timestamp=0.0, metadata=None, error=error)
        MOBILE_FRAME_CACHE.update(bytes=b'', timestamp=0.0, metadata=None)
        FRAME_HISTORY.clear()
        FRAME_READY.clear()
        MOBILE_FRAME_READY.clear()
        FRAME_CHANGED.notify_all()


def frame_is_fresh(cache) -> bool:
    return bool(cache['bytes']) and 0 <= time.monotonic() - cache['timestamp'] <= FRAME_STALL_SECONDS


def publish_frame(payload: bytes, stamp: float, metadata) -> None:
    global FRAME_SEQUENCE
    with FRAME_CHANGED:
        FRAME_SEQUENCE += 1
        FRAME_HISTORY.append((FRAME_SEQUENCE, payload, metadata))
        FRAME_CACHE.update(timestamp=stamp, bytes=payload, metadata=metadata, error='')
        FRAME_CHANGED.notify_all()
    FRAME_READY.set()


def update_mobile_frame(payload: bytes, timestamp: float, metadata=None, image=None) -> None:
    global MOBILE_LAST_ENCODED_AT
    if timestamp - MOBILE_LAST_ENCODED_AT < MOBILE_INTERVAL_SECONDS:
        return
    if image is None:
        image = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        return
    # Budget only the browser MJPEG fallback. Full-resolution recognition and recording use FRAME_CACHE.
    for scale, quality in ((1, MOBILE_JPEG_QUALITY), (.75, 58), (.5, 50), (.33, 40), (.2, 35)):
        size = (max(1, round(MOBILE_WIDTH * scale)), max(1, round(MOBILE_HEIGHT * scale)))
        resized = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
        ok, encoded = cv2.imencode('.jpg', resized, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if ok and encoded.nbytes <= 21 * 1024:
            break
    else:
        return
    with FRAME_LOCK:
        MOBILE_FRAME_CACHE.update({'timestamp': timestamp, 'bytes': encoded.tobytes(), 'metadata': metadata})
    MOBILE_LAST_ENCODED_AT = timestamp
    MOBILE_FRAME_READY.set()


def build_capture_command() -> list[str]:
    command = [
        'ffmpeg',
        '-hide_banner',
        '-loglevel', 'error',
        '-fflags', '+nobuffer+discardcorrupt' if LOW_LATENCY else '+genpts+discardcorrupt',
        '-flags', 'low_delay',
        '-thread_queue_size', '32' if LOW_LATENCY else '512',
    ]
    command.extend([
        '-rtsp_transport', RTSP_TRANSPORT,
        '-analyzeduration', '0',
        '-probesize', '32768',
    ])
    command.extend(['-i', INPUT_URL])
    rotation_filter = {90: 'transpose=clock', 180: 'hflip,vflip', 270: 'transpose=cclock'}.get(VIDEO_ROTATION_DEG)
    if rotation_filter:
        command.extend(['-vf', rotation_filter])
    command.extend([
        '-r', str(FRAME_FPS),
        '-an',
        '-c:v', 'mjpeg',
        '-q:v', '6',
        '-f', 'image2pipe',
        'pipe:1'
    ])
    return command


def capture_loop() -> None:
    if ALIGNMENT_ENABLED:
        capture_shared_frames()
        return
    while True:
        clock = FrameClock()
        process = None
        try:
            process = subprocess.Popen(
                build_capture_command(),
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                bufsize=0,
            )
            if process.stdout:
                os.set_blocking(process.stdout.fileno(), False)

            frame_buffer = bytearray()
            waiting_for_first_frame = True
            deadline = time.monotonic() + FIRST_FRAME_TIMEOUT_SECONDS

            while True:
                if process.poll() is not None:
                    break
                if not process.stdout:
                    break

                remaining = max(0.0, deadline - time.monotonic())
                ready, _, _ = select.select([process.stdout.fileno()], [], [], min(0.6, remaining))
                if ready:
                    chunk = os.read(process.stdout.fileno(), 65536)
                    if not chunk:
                        break

                    frame_buffer.extend(chunk)
                    while True:
                        start = frame_buffer.find(b'\xff\xd8')
                        if start == -1:
                            if len(frame_buffer) > 1048576:
                                frame_buffer.clear()
                            break

                        end = frame_buffer.find(b'\xff\xd9', start + 2)
                        if end == -1:
                            if start > 0:
                                del frame_buffer[:start]
                            break

                        payload = bytes(frame_buffer[start:end + 2])
                        del frame_buffer[:end + 2]
                        if len(payload) < 1024:
                            continue

                        # The pipe supplies JPEGs without source PTS. Identify each
                        # frame at host reception before publishing it to consumers.
                        metadata = clock.observe(None, None)
                        stamp = time.monotonic()
                        publish_frame(payload, stamp, metadata)
                        update_mobile_frame(payload, stamp, metadata)
                        waiting_for_first_frame = False
                        deadline = time.monotonic() + FRAME_STALL_SECONDS

                if time.monotonic() >= deadline:
                    if waiting_for_first_frame:
                        raise RuntimeError(f'No first gimbal JPEG within {FIRST_FRAME_TIMEOUT_SECONDS:g}s; reconnecting')
                    raise RuntimeError('gimbal rtsp stream stalled; reconnecting')

            returncode = process.poll()
            if returncode is None:
                raise RuntimeError('ffmpeg closed its gimbal JPEG output')
            raise RuntimeError(f'ffmpeg gimbal process exited with code {returncode}')
        except Exception as error:
            clear_capture_frames(str(error))
        finally:
            if process and process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            if process and process.stdout:
                process.stdout.close()

        time.sleep(0.4)


def capture_shared_frames():
    clock = FrameClock()
    rotation = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}.get(VIDEO_ROTATION_DEG)
    while True:
        clock.reset()
        try:
            with av.open(INPUT_URL, options={'rtsp_transport': RTSP_TRANSPORT,
                         'fflags': '+discardcorrupt'}, timeout=(4.0, FRAME_STALL_SECONDS)) as source:
                stream = source.streams.video[0]
                stream.codec_context.thread_count = 2
                for frame in source.decode(stream):
                    if frame.is_corrupt:
                        continue
                    metadata = clock.observe(frame.pts, frame.time_base)
                    image = frame.to_ndarray(format='bgr24')
                    if rotation is not None:
                        image = cv2.rotate(image, rotation)
                    ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 88])
                    if not ok:
                        continue
                    payload, stamp = encoded.tobytes(), time.monotonic()
                    publish_frame(payload, stamp, metadata)
                    update_mobile_frame(payload, stamp, metadata, image)
            raise RuntimeError('Video input ended')
        except (av.error.FFmpegError, OSError, RuntimeError, ValueError, IndexError) as error:
            clear_capture_frames(str(error))
        time.sleep(0.4)


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True


class GimbalStreamHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        print('[gimbal-stream] ' + fmt % args)

    def _send_common_headers(self):
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods', 'GET, OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')

    def _send_json(self, payload, status=200):
        encoded = json.dumps(payload).encode('utf-8')
        self.send_response(status)
        self._send_common_headers()
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(encoded)))
        self.end_headers()
        try:
            self.wfile.write(encoded)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def do_OPTIONS(self):
        self.send_response(204)
        self._send_common_headers()
        self.end_headers()

    def do_GET(self):
        path = urlsplit(self.path).path

        if path in ('/healthz', '/health'):
            with FRAME_LOCK:
                status = {'ok': True, 'inputUrl': INPUT_URL, 'inputType': 'rtsp', 'lastError': FRAME_CACHE['error'],
                          'ready': frame_is_fresh(FRAME_CACHE), 'shared_frame_alignment': ALIGNMENT_ENABLED,
                          'cinema_frame_ready': frame_is_fresh(FRAME_CACHE) and bool(FRAME_HISTORY)}
            self._send_json(status)
            return

        if path == '/_cinema-frame.jpg':
            if self.client_address[0] not in ('127.0.0.1', '::1'):
                self.send_error(404)
                return
            wanted = parse_qs(urlsplit(self.path).query).get('id', [None])[0]
            with FRAME_LOCK:
                # PPO consumes host-observed frame time and identity. Frames from
                # the FFmpeg pipe carry both, even without container timestamps.
                match = next(((payload, meta) for _, payload, meta in reversed(FRAME_HISTORY)
                              if wanted is None or meta['frame_id'] == wanted), None) if frame_is_fresh(FRAME_CACHE) else None
            if not match:
                self.send_error(404)
                return
            payload, meta = match
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(payload)))
            self.send_header('Cache-Control', 'no-store')
            for key, header in FRAME_HEADERS.items():
                if meta.get(key) is not None:
                    self.send_header(header, str(meta[key]))
            self.end_headers()
            self.wfile.write(payload)
            return

        if path in ('/_record.mjpg', '/_frame-events'):
            if self.client_address[0] not in ('127.0.0.1', '::1') or not ALIGNMENT_ENABLED:
                self.send_response(404)
                self.end_headers()
                return
            self.stream_aligned_frames(path == '/_frame-events')
            return

        if path in ('/stream', '/stream.mjpg', '/mobile', '/mobile.mjpg'):
            mobile = path in ('/mobile', '/mobile.mjpg')
            ready = MOBILE_FRAME_READY if mobile else FRAME_READY
            if not ready.wait(timeout=FIRST_FRAME_TIMEOUT_SECONDS):
                with FRAME_LOCK:
                    err = FRAME_CACHE['error'] or 'Gimbal stream not ready yet.'
                self._send_json({'ok': False, 'message': err, 'inputUrl': INPUT_URL}, status=503)
                return

            try:
                self.send_response(200)
                self._send_common_headers()
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=ffmpeg')
                self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
                self.send_header('Connection', 'close')
                self.end_headers()

                last_sent_at = 0.0
                while True:
                    with FRAME_LOCK:
                        cache = MOBILE_FRAME_CACHE if mobile else FRAME_CACHE
                        frame = cache['bytes'] if frame_is_fresh(cache) else b''
                        ts = cache['timestamp']
                        metadata = cache['metadata']
                        err = FRAME_CACHE['error']

                    if not frame:
                        if err:
                            return
                        time.sleep(0.05)
                        continue

                    if ts <= last_sent_at:
                        time.sleep(0.02)
                        continue

                    header = (
                        b'--ffmpeg\r\n'
                        b'Content-Type: image/jpeg\r\n'
                        + f'Content-Length: {len(frame)}\r\n'.encode('ascii')
                        + frame_headers(metadata)
                        + f'Date: {formatdate(usegmt=True)}\r\n\r\n'.encode('ascii')
                    )
                    self.wfile.write(header)
                    self.wfile.write(frame)
                    self.wfile.write(b'\r\n')
                    self.wfile.flush()
                    last_sent_at = ts
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            return

        if path in ('/', '/snapshot.jpg', '/frame.jpg'):
            with FRAME_LOCK:
                frame = FRAME_CACHE['bytes'] if frame_is_fresh(FRAME_CACHE) else b''
                err = FRAME_CACHE['error']
            if not frame:
                self._send_json({'ok': False, 'message': err or 'Gimbal stream not ready yet.', 'inputUrl': INPUT_URL}, status=503)
                return

            self.send_response(200)
            self._send_common_headers()
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(frame)))
            self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
            self.end_headers()
            self.wfile.write(frame)
            return

        self.send_response(404)
        self.end_headers()

    def stream_aligned_frames(self, events):
        self.send_response(200)
        self.send_header('Content-Type', 'application/x-ndjson' if events else 'multipart/x-mixed-replace; boundary=ffmpeg')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.connection.settimeout(4)
        with FRAME_LOCK:
            sequence = FRAME_SEQUENCE
        try:
            while True:
                with FRAME_CHANGED:
                    FRAME_CHANGED.wait_for(lambda: FRAME_SEQUENCE > sequence, timeout=1)
                    available = [(seq, payload, meta) for seq, payload, meta in FRAME_HISTORY if seq > sequence]
                if not available and events:
                    self.wfile.write(b'\n')
                for sequence, jpeg, metadata in available:
                    if events:
                        self.wfile.write(json.dumps(metadata, separators=(',', ':')).encode('ascii') + b'\n')
                    else:
                        self.wfile.write(b'--ffmpeg\r\nContent-Type: image/jpeg\r\n'
                                         + f'Content-Length: {len(jpeg)}\r\n'.encode('ascii')
                                         + frame_headers(metadata) + b'\r\n' + jpeg + b'\r\n')
                self.wfile.flush()
        except OSError:
            pass


if __name__ == '__main__':
    capture_thread = threading.Thread(target=capture_loop, name='gimbal-rtsp-capture', daemon=True)
    capture_thread.start()
    server = ThreadingHTTPServer((PROXY_HOST, PROXY_PORT), GimbalStreamHandler)
    print(f'[gimbal-stream] Input: {INPUT_URL}')
    print(f'[gimbal-stream] Listening on http://{PROXY_HOST}:{PROXY_PORT}/stream.mjpg')
    server.serve_forever()
