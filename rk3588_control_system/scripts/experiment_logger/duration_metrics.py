"""Monotonic duration metrics for the passive snapshot recorder."""
import math

class DurationMetrics:
    def __init__(self, timeout_ms=700):
        self.timeout_ns = int(timeout_ms * 1_000_000)
        self.snapshot_ns = None
        self.follow_active = None
        self.follow_start = None
        self.follow_duration = 0
        self.capture = None
        self.capture_evidence = None

    def observe(self, packet):
        at = int(packet['mono_ns'])
        if self.snapshot_ns is not None and at <= self.snapshot_ns:
            return
        self.snapshot_ns = at
        state = packet.get('state', {})
        active = state.get('follow', {}).get('active')
        if isinstance(active, bool):
            if active and self.follow_active is False:
                self.follow_start, self.follow_duration = at, 0
            elif active and self.follow_active is None:
                # An already active run may predate this recorder.
                self.follow_duration = None
            elif not active and self.follow_active is True:
                self.follow_duration = (at-self.follow_start)/1e6 if self.follow_start is not None else None
                self.follow_start = None
            self.follow_active = active
        gimbal = state.get('gimbal', {})
        target = gimbal.get('lastTarget') or {}
        track = gimbal.get('trackStatus') or {}
        locked = gimbal.get('trackingActive') is True and gimbal.get('trackWorkerActive') is True
        measured = (locked and track.get('locked') is True and target.get('locked') is True
                    and target.get('coasting') is not True
                    and target.get('status') not in ('coast', 'predict', 'predicted', 'lost')
                    and target.get('id') is not None)
        stamp = target.get('timestamp')
        wall = int(packet.get('wall_ns', 0))
        if not measured or not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
            self.capture = None
            self.capture_evidence = at
            return
        observed = at - (wall-int(stamp*1_000_000))
        if observed > at or at-observed > self.timeout_ns:
            self.capture = None
            self.capture_evidence = at
            return
        if self.capture_evidence is not None and observed <= self.capture_evidence:
            return
        self.capture_evidence = observed
        key = (gimbal.get('trackMode'), target['id'])
        previous = self.capture
        start = (previous['start'] if previous and previous['key'] == key
                 and observed-previous['last'] <= self.timeout_ns else observed)
        self.capture = {'key': key, 'start': start, 'last': observed}

    def values(self, now_ns):
        fresh = self.snapshot_ns is not None and 0 <= now_ns-self.snapshot_ns <= self.timeout_ns
        follow = ((now_ns-self.follow_start)/1e6 if self.follow_start is not None else self.follow_duration)
        capture = self.capture
        valid = fresh and capture and 0 <= now_ns-capture['last'] <= self.timeout_ns
        return {'follow_duration_ms': follow if fresh else None,
                'target_capture_duration_ms': (capture['last']-capture['start'])/1e6 if valid else 0}
