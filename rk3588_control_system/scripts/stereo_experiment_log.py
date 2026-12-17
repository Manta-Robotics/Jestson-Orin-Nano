"""Persist synchronized stereo frames only during a live experiment session."""
from dataclasses import dataclass
from hashlib import sha256
import json
import os
from pathlib import Path
from queue import Empty, Full, Queue
import re
import shutil
import sys
from threading import Event, Thread
import time

import cv2


SESSION_NAME = re.compile(r'session_[0-9]{8}_[0-9]{6}_[a-f0-9]{8}')
HEARTBEAT_NS = 3_000_000_000
JPEG_QUALITY = 88


@dataclass(frozen=True)
class Session:
    directory: Path
    start_ns: int
    record_pairs: bool
    cutoff_ns: int | None

    def allows(self, capture_ns):
        return capture_ns >= self.start_ns and (self.cutoff_ns is None or capture_ns <= self.cutoff_ns)


def current_boot_id():
    return Path('/proc/sys/kernel/random/boot_id').read_text(encoding='ascii').strip()


def active_session(root, boot_id, *, draining=False):
    """Reject passive, finished, stale, foreign-boot and out-of-root sessions."""
    try:
        current = json.loads((root / 'current.json').read_text(encoding='utf-8'))
        name = current['session_id']
        if not SESSION_NAME.fullmatch(name):
            return None
        directory = (root / name).resolve(strict=True)
        if directory.parent != root or directory != Path(current['session']).resolve():
            return None
        manifest = json.loads((directory / 'manifest.json').read_text(encoding='utf-8'))
        cutoff_value = manifest.get('stereo_cutoff_mono_ns')
        cutoff = int(cutoff_value) if cutoff_value is not None else None
        eligible = manifest.get('status') == 'running'
        if draining and cutoff is not None:
            eligible = eligible or manifest.get('status') in ('closed', 'partial')
        if (manifest.get('schema_version') != 2 or not eligible
                or manifest.get('boot_id') != boot_id or manifest.get('session_id') != name):
            return None
        try:
            status = json.loads((root / 'status.json').read_text(encoding='utf-8'))
            if status.get('session_id') == name and status.get('state') == 'failed':
                return None
        except (OSError, ValueError, AttributeError):
            pass
        commit = json.loads((directory / 'commit.json').read_text(encoding='utf-8'))
        now = time.monotonic_ns()
        start, heartbeat = int(manifest['session_start_mono_ns']), int(commit['last_flush_ns'])
        if 0 < start <= heartbeat <= now and now - heartbeat <= HEARTBEAT_NS:
            return Session(directory, start, manifest.get('stereo_record_pairs') is True, cutoff)
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
        pass
    return None


def append_index(path, entry):
    row = (json.dumps(entry, ensure_ascii=False, allow_nan=False, separators=(',', ':')) + '\n').encode('utf-8')
    with path.open('a+b') as index:
        offset = index.seek(0, os.SEEK_END)
        if offset:
            index.seek(-1, os.SEEK_END)
            if index.read(1) != b'\n':
                # Recover after a process or power failure interrupted an append.
                end = offset
                while end:
                    start = max(0, end - 4096)
                    index.seek(start)
                    newline = index.read(end - start).rfind(b'\n')
                    if newline >= 0:
                        offset = start + newline + 1
                        break
                    end = start
                else:
                    offset = 0
                index.truncate(offset)
        try:
            index.write(row)
            index.flush()
            os.fsync(index.fileno())
        except OSError:
            index.truncate(offset)
            raise


def append_frame(directory, frame, record):
    index = directory / 'frames.jsonl'
    if frame is None:
        append_index(index, {**record, 'media_file': None, 'byte_offset': None, 'byte_length': None})
        return

    filename = f"raw-{record['stream_epoch']}.mjpg"
    with (directory / filename).open('ab') as media:
        offset = media.tell()
        try:
            # Index a frame only after its complete JPEG is durable.
            media.write(frame)
            media.flush()
            os.fsync(media.fileno())
            append_index(index, {**record, 'media_file': filename, 'byte_offset': offset, 'byte_length': len(frame)})
        except (OSError, ValueError):
            media.truncate(offset)
            raise


class StereoExperimentLog:
    def __init__(self, config, optical_calibration):
        self.root = Path(config['directory']).resolve()
        self.min_free_bytes = int(config.get('min_free_gb', 2) * 1024**3)
        self.boot_id = current_boot_id()
        self.calibration = Path(optical_calibration).read_bytes()
        self.calibration_name = f"optical-{sha256(self.calibration).hexdigest()[:16]}.npz"
        self.queue = Queue(maxsize=6)
        self.closed = Event()
        self.session = None
        self.drop_total = 0
        self.worker = Thread(target=self._save_frames, name='stereo-experiment-log', daemon=True)
        self.worker.start()

    @property
    def active(self):
        return self.session is not None and not self.closed.is_set()

    def submit(self, pair, record):
        session = self.session
        if session is None or self.closed.is_set():
            return
        capture = int(record['capture_mono_ns'])
        if not session.allows(capture):
            return
        h, w = pair.shape[:2]
        try:
            self.queue.put_nowait((session, pair if session.record_pairs else None, {
                **record,
                'schema_version': 1,
                'session_id': session.directory.name,
                'session_t_ms': round((capture - session.start_ns) / 1_000_000, 3),
                'queue_dropped_total': self.drop_total,
                'frame_width_px': w,
                'frame_height_px': h,
                'eye_width_px': w // 2,
                'layout': 'calibration_left_then_right',
            }))
        except Full:
            self.drop_total += 1

    def close(self):
        self.closed.set()
        self.worker.join(timeout=3)

    def _save_frames(self):
        last_error = None
        while not self.closed.is_set() or not self.queue.empty():
            current = active_session(self.root, self.boot_id, draining=True)
            self.session = current if current and current.cutoff_ns is None else None
            try:
                session, pair, record = self.queue.get(timeout=.20)
            except Empty:
                continue
            capture = int(record['capture_mono_ns'])
            try:
                if shutil.disk_usage(session.directory).free < self.min_free_bytes:
                    raise OSError('Experiment log storage reserve reached')
                jpeg = None
                if pair is not None:
                    ok, encoded = cv2.imencode('.jpg', pair, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
                    if not ok:
                        raise ValueError('Stereo JPEG encoding failed')
                    jpeg = encoded.tobytes()
                current = active_session(self.root, self.boot_id, draining=True)
                if (current is None or current.directory != session.directory
                        or current.start_ns != session.start_ns or not current.allows(capture)):
                    continue
                directory = session.directory / 'stereo'
                directory.mkdir(mode=0o700, exist_ok=True)
                optical = directory / self.calibration_name
                if not optical.exists():
                    temporary = optical.with_suffix('.tmp')
                    with temporary.open('wb') as output:
                        output.write(self.calibration)
                        output.flush()
                        os.fsync(output.fileno())
                    temporary.replace(optical)
                append_frame(directory, jpeg, {
                    **record,
                    'optical_calibration': self.calibration_name,
                })
                last_error = None
            except (OSError, ValueError, cv2.error) as error:
                message = str(error)
                if message != last_error:
                    print(f'Stereo experiment log: {message}', file=sys.stderr, flush=True)
                    last_error = message
        self.session = None

