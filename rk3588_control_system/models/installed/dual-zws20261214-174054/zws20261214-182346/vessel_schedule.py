"""Automatic 02/03 scheduling. Only live, measured frames enter the existing snapshot code."""
from concurrent.futures import ThreadPoolExecutor
import json
import threading
import time

from vessel_measurements import snapshot


class SecondStream:
    """A single owner for the second TRT context, from allocation through shutdown."""
    def __init__(self, factory, shared):
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='trt03')
        self.job = self.detector = None
        try:
            self.detector = self.worker.submit(factory, None, shared).result()
            self.worker.submit(self.detector.validate).result()
        except Exception:
            self.close()
            raise

    def start(self, poll):
        if self.job:
            raise RuntimeError('03 already running')
        self.stop = threading.Event()
        def serve():
            while not self.stop.is_set():
                poll()
                self.stop.wait(.004)
        self.job = self.worker.submit(serve)

    def check(self):
        if self.job.done():
            self.job.result()  # Propagate GPU errors instead of silently losing 03.

    def close(self):
        try:
            if self.job:
                self.stop.set()
                self.job.result()
        finally:
            try:
                if self.detector is not None:
                    self.worker.submit(self.detector.close).result()
            finally:
                self.worker.shutdown(wait=True)


class AutoFrames:
    """Sample from the capture slots only when a lane is free. No GPU work queue."""
    def __init__(self):
        self.reset(None)

    def reset(self, task):
        self.task = task
        self.seq = [0]*3
        self.stamp = [0]*3
        self.display = [None]*3

    def take(self, k, item):
        if not item or item[0] < self.task[2]:
            return None
        # Cap each lane at 12.5 Hz on capture time. At 10/15 Hz input this
        # selects 10/7.5 Hz without delaying a frame until a periodic tick.
        if self.stamp[k] and item[0] - self.stamp[k] < 80_000_000:
            return None
        self.stamp[k] = item[0]
        self.seq[k] += 1
        return (*item, self.seq[k])


class AutoFeed:
    """Two independent range workers. Preserve board metadata and atomic file format."""
    def __init__(self, current, ranges, rescues, write, log, clock=time.time_ns):
        self.current, self.ranges, self.rescues = current, ranges, rescues
        self.write, self.log, self.clock = write, log, clock
        self.cv = threading.Condition()
        self.closed = False
        self.threads = []
        self.reset(None)

    def start(self):
        for fn, args in ((self._range,(1,)), (self._range,(2,)), (self._publish,())):
            t = threading.Thread(target=fn,args=args,daemon=True)
            self.threads.append(t)
            t.start()

    def close(self):
        with self.cv:
            self.closed = True
            self.cv.notify_all()
        for thread in self.threads:
            thread.join()

    def reset(self, task):
        with self.cv:
            self.task = task if task and task[0]=='vessel' and task[1] else None
            self.pending = [None]*3
            self.generation = object()
            self.high = [0]*3
            self.completed = [None]*3
            self.changed = set()
            self.cv.notify_all()

    def submit(self, task, k, item, meta, box):
        with self.cv:
            if (self.closed or not self.task or task != self.task or task != self.current()
                    or item[0]<task[2] or item[0]<=self.high[k]):
                return
            self.high[k] = item[0]
            if not box or not 0 <= self.clock()-item[0] <= 350_000_000:
                # Invalidate the old fix immediately, even if a previous depth
                # computation is still running. Keep the board diagnostic codes.
                self.pending[k] = None
                info,boxes,data = [None]*3,[None]*3,[None]*3
                info[k],data[k] = meta,item
                packet = snapshot(task,info,boxes,data,None,self.ranges,self.clock)
                self.completed[k] = item[0],None,packet['diagnostics'][k],meta,None
                self.changed.add(k)
            else:
                self.pending[k] = task,item,meta,box,self.generation
            self.cv.notify_all()

    def _range(self,k):
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.closed or self.pending[k] is not None)
                if self.closed:
                    return
                task,item,meta,box,generation = self.pending[k]
                self.pending[k] = None
            stamp = item[0]
            info,boxes,data = [None]*3,[None]*3,[None]*3
            info[k],boxes[k],data[k] = meta,box,item
            try:
                packet = snapshot(task,info,boxes,data,self.rescues[k],self.ranges,self.clock)
                view,diag = packet['views'][k],packet['diagnostics'][k]
            except Exception as exc:
                self.log.put('feed_error',error=type(exc).__name__,identity=task[1])
                view,diag = None,dict(reason='measurement_error')
            del item,data
            with self.cv:
                if self.closed or task != self.task or task != self.current():
                    continue
                # Suppress late completion after a newer miss. A continuous
                # stream of valid detections must not starve a slow matcher.
                if (generation is not self.generation or
                        (self.completed[k] and self.completed[k][0] >= stamp)):
                    continue
                self.completed[k] = stamp,view,diag,meta,box
                self.changed.add(k)
                self.cv.notify_all()

    def _publish(self):
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.closed or self.changed,timeout=.14)
                if self.closed:
                    return
                task,generation = self.task,self.generation
                rows = self.completed.copy()
                changed,self.changed = self.changed,set()
            if not task or task != self.current():
                continue
            try:
                info,boxes,data = [None]*3,[None]*3,[None]*3
                # Use the installed producer's header (including 01 rectification).
                packet = snapshot(task,info,boxes,data,None,self.ranges,self.clock)
                now = self.clock()
                packet['at'] = now//1_000_000
                for k in (1,2):
                    if not rows[k]: continue
                    stamp,view,diag,meta,box = rows[k]
                    if 0 <= now-stamp <= 400_000_000:
                        packet['views'][k],packet['diagnostics'][k] = view,diag
                    if k in changed:
                        info[k],boxes[k],data[k] = meta,box,(stamp,None)
                payload = json.dumps(packet,separators=(',',':'),allow_nan=False).encode()
                if task == self.current() and generation is self.generation:
                    self.write(payload)
                    if changed:
                        self.log.feed(task,info,boxes,data,packet)
            except Exception as exc:
                self.log.put('feed_error',error=type(exc).__name__,identity=task[1])
