"""Bounded, asynchronous MANTA vision diagnostics. Never enqueue images or write to protocol stdout."""
import atexit
import json
import os
from pathlib import Path
import queue
import shutil
import sys
import threading
import time
import uuid

SEGMENT = 32 * 1024**2
LIMIT = 2 * 1024**3
RESERVE = 5 * 1024**3


def _number(x):
    if hasattr(x, 'item') and getattr(x, 'ndim', 0) == 0:
        return x.item()
    if hasattr(x, 'tolist') and x.size <= 16:
        return x.tolist()
    raise TypeError(type(x).__name__)


def _session():
    try:
        f = Path.home() / 'manta_logs/current.json'
        return json.loads(f.read_bytes()).get('session_id')
    except Exception:
        return None


class FrameLog:
    def __init__(self, source, directory=None):
        self.source = source
        self.path = directory or Path.home() / 'manta_vision_logs'
        self.q = queue.Queue(1024)
        self.stop = threading.Event()
        self.written = self.dropped = self.errors = self.n = 0
        self.part = self.size = 0
        self.used = None
        self.last_error = None
        self.last_warn = self.status_at = self.scan_at = 0
        self.writer = uuid.uuid4().hex[:12]
        self.thread = threading.Thread(target=self._run, name='vision-jsonl', daemon=True)
        try:
            self.thread.start()
            atexit.register(self.close)
        except Exception:
            self.errors += 1

    def close(self):
        self.stop.set()
        if self.thread.is_alive():
            self.thread.join(1.1)

    def put(self, kind, **fields):
        try:
            self.q.put_nowait(dict(kind=kind, wall_ms=time.time_ns() // 1000000,
                                   mono_ns=str(time.monotonic_ns()), **fields))
        except Exception:
            self.dropped += 1

    def _warn(self, exc):
        self.errors += 1
        self.last_error = type(exc).__name__ + ': ' + str(exc)[:130]
        now = time.monotonic()
        if now - self.last_warn > 60 or not self.last_warn:
            self.last_warn = now
            try:
                print('[vision-log]', self.source, self.last_error, file=sys.stderr, flush=True)
            except Exception:
                pass

    def _status(self):
        self.path.mkdir(mode=0o700, parents=True, exist_ok=True)
        p = self.path / (self.source + '.status.json')
        tmp = p.with_suffix('.' + self.writer + '.tmp')
        state = dict(source=self.source, pid=os.getpid(), writer=self.writer, at_ms=time.time_ns() // 1000000,
                     queued=self.q.qsize(), rows=self.written, dropped=self.dropped, errors=self.errors,
                     last_error=self.last_error, bytes=self.used, limit_bytes=LIMIT)
        tmp.write_text(json.dumps(state), encoding='utf8')
        tmp.replace(p)

    def _flush(self, batch):
        self.path.mkdir(mode=0o700, parents=True, exist_ok=True)
        now = time.monotonic()
        if self.used is None or now - self.scan_at >= 60:
            self.used = sum(f.stat().st_size for f in self.path.glob(self.source + '-*.jsonl'))
            self.scan_at = now
        if shutil.disk_usage(self.path).free < RESERVE or self.used >= LIMIT:
            raise OSError('disk reserve or source quota reached')
        session = _session()
        lines = []
        for row in batch:
            try:
                self.n += 1
                row.update(schema=1, session_id=session, writer=self.writer, source=self.source,
                           row_no=self.n, dropped_total=self.dropped)
                lines.append(json.dumps(row, separators=(',', ':'), allow_nan=False, default=_number))
            except Exception as e:
                self._warn(e)
                self.dropped += 1
        if not lines:
            return
        data = ('\n'.join(lines) + '\n').encode()
        if self.used + len(data) > LIMIT:
            raise OSError('source quota reached')
        if not self.part or self.size + len(data) > SEGMENT:
            self.part += 1
            self.size = 0
            self.file = self.path / f'{self.source}-{time.time_ns()//1000000}-{self.writer}-{self.part:04d}.jsonl'
        with self.file.open('ab') as f:
            f.write(data)
        self.size += len(data)
        self.used += len(data)
        self.written += len(lines)
        self.last_error = None

    def _run(self):
        while True:
            self.stop.wait(.35)
            batch = []
            try:
                while len(batch) < 256:
                    batch.append(self.q.get_nowait())
            except queue.Empty:
                pass
            if batch:
                try:
                    self._flush(batch)
                except Exception as exc:
                    self.dropped += len(batch)
                    self._warn(exc)
            end = self.stop.is_set() and self.q.empty()
            now = time.monotonic()
            if end or now - self.status_at >= 5 or not self.status_at:
                try:
                    self._status()
                except Exception as exc:
                    self._warn(exc)
                self.status_at = now
            if end:
                break

    def primary(self, task, stamp, mono, frame_id, seq, status, obs, candidate, local, infer_ms, bayes=None):
        try:
            if not task.get('target_type'):
                return
            o = obs or {}
            self.put('inference', camera=1, mode='task', request_id=task.get('request_id'),
                     generation=task.get('generation'), target=task.get('target_type'),
                     model=task.get('model_id'), frame_id=frame_id, seq=seq,
                     capture_ms=stamp, capture_mono_ns=str(round(mono*1000000)),
                     age_ms=round(time.monotonic_ns()/1e6-mono, 3), inference_ms=infer_ms,
                     status=status, result=o.get('status'), track_id=o.get('track_id'),
                     selection=o.get('selection_reason'), image=o.get('image'),
                     score=o.get('model_confidence'), xyz_camera_m=o.get('xyz_camera_m'),
                     depth_valid=o.get('depth_valid'), crop_confirmed=local,
                     candidate_box=candidate[0] if candidate else None,
                     candidate_score=candidate[1] if candidate else None, bayes=bayes)
        except Exception:
            self.dropped += 1

    def view(self, kind, task, k, stamp, **fields):
        try:
            req, gen = task[1] or (None, None)
            self.put(kind, mode='manual' if task[0]=='manual' else 'task',
                     request_id=req, generation=gen, target='vessel', camera=k+1,
                     capture_ns=str(stamp), capture_ms=stamp//1000000,
                     frame_id=f'{k+1}/{stamp}', age_ms=round((time.time_ns()-stamp)/1e6, 3), **fields)
        except Exception:
            self.dropped += 1

    def infer(self, task, k, stamp, seq, status, model_status, raw, shown, track, start, current, bayes=None):
        try:
            box = shown or {}
            self.view('inference', task, k, stamp, seq=seq, status=status, result=model_status,
                      inference_ms=round((time.monotonic_ns()-start)/1e6, 3) if start else None,
                      image={'width':1280, 'height':720, 'bbox_xyxy_px':(raw or {}).get('xyxy')},
                      score=(raw or {}).get('confidence'), track_id=track,
                      tracking=box.get('tracking_state'), display_box=box.get('xyxy'),
                      display_score=box.get('confidence'), review_eye=box.get('display_eye'),
                      task_changed=task!=current, bayes=bayes)
        except Exception:
            self.dropped += 1

    def feed(self, task, info, measured, data, feed):
        try:
            for k in (1, 2):
                if not data[k]:
                    continue
                stamp = data[k][0]
                meta = info[k] or {}
                hit = feed['views'][k] if feed else None
                box = measured[k]
                # Describe the actual snapshot. Never infer acceptance from a preview overlay.
                if hit:
                    reason = 'position' if hit.get('xy') is not None else 'ray_only'
                elif not feed:
                    reason = 'no_feed'
                elif not box:
                    reason = 'no_measured_box'
                elif meta.get('tracking_state') != 'observed' or meta.get('state') != 'detected':
                    reason = 'not_observed'
                elif not .60 <= meta.get('instant_score', 0) <= 1:
                    reason = 'score_rejected'
                elif not (2 <= box[0] < box[2] <= 1277 and 2 <= box[1] < box[3] <= 717
                          and box[2]-box[0] >= 22 and box[3]-box[1] >= 14):
                    reason = 'box_rejected'
                else:
                    reason = 'not_exported'
                self.view('feed', task, k, stamp, feed_ms=feed.get('at') if feed else None,
                          status=meta.get('state'), tracking=meta.get('tracking_state'),
                          measured_box=box, score=meta.get('instant_score'), reason=reason,
                          bayes=meta.get('bayes'),
                          preview_range_m=meta.get('range_m'), preview_test=meta.get('range_test'),
                          xy_m=(hit or {}).get('xy'), ray=(hit or {}).get('ray'))
        except Exception:
            self.dropped += 1

    def manual(self, task, group):
        try:
            for k, r in enumerate(group['v']):
                if r:
                    q = r.get('xy') or {}
                    self.view('manual_depth', task, k, r['n'], status=r.get('state'),
                              skip=r.get('skip'), tracking=r.get('tracking'), score=r.get('score'),
                              bayes=(r.get('meta') or {}).get('bayes'),
                              box=r.get('box'), position={a:q.get(a) for a in ('x','y','m','deg')})
        except Exception:
            self.dropped += 1
