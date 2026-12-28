"""Single-camera display filter. The raw estimates and their age are never rewritten."""
from collections import deque
import json, math
from pathlib import Path
from statistics import median

SCALE=json.loads(Path(__file__).with_name('calibration.json').read_text('utf8'))['factor']
# Keep a position through a short Jetson inference/depth interruption. Clear it
# only after a sustained loss of fresh measurements.
LIVE_MS=850
HOLD_MS=4000
HYSTERESIS=.018
MOVE_THRESHOLD=.075
PENDING_COUNT=5
PENDING_MAX_AGE=.90
PENDING_SPREAD=.040

def distance(a,b):
    return math.hypot(a[0]-b[0],a[1]-b[1])

def middle(samples):
    return [median(p[i] for p in samples) for i in (0,1)]

def quantize(p):
    return [round(x,3) if abs(x)>=.0005 else 0. for x in p]

class Position:
    def __init__(self,k):
        self.scale=SCALE if k==1 else 1.
        self.history=deque(maxlen=56)
        self.shown=self.last_stamp=None
        self.pending=deque(maxlen=PENDING_COUNT)
        self.until=-1e6
        self.last_capture=-1e6
        self.settle=None

    def reset(self):
        self.shown=self.settle=None
        self.pending.clear()
        self.history.clear()
        self.until=-1e6

    def accept(self,t,p):
        if self.shown is None:
            # Initial lock requires three mutually consistent measurements.
            if (self.pending and
                (t-self.pending[-1][0]>.65 or
                 distance(p,self.pending[-1][1])>.10)):
                self.pending.clear()
            self.pending.append((t,p))
            if len(self.pending)<3:
                return False
            candidate=middle([item[1] for item in self.pending])
            if max(distance(item[1],candidate) for item in self.pending)>.05:
                self.pending.clear()
                self.pending.append((t,p))
                return False
            self.history.clear()
            self.history.extend(self.pending)
            self.shown=quantize(candidate)
            self.pending.clear()
            self.settle=t+5.0
        elif distance(p,self.shown)>MOVE_THRESHOLD:
            # A stationary target must produce a sustained, compact cluster
            # before the displayed point is moved. Keep old coordinates visible
            # while the candidate is being confirmed.
            if (self.pending and
                (t-self.pending[-1][0]>PENDING_MAX_AGE or
                 distance(p,self.pending[-1][1])>.09)):
                self.pending.clear()
            self.pending.append((t,p))
            if len(self.pending)>=PENDING_COUNT:
                candidate=middle([item[1] for item in self.pending])
                compact=max(distance(item[1],candidate) for item in self.pending)<=PENDING_SPREAD
                if compact and distance(candidate,self.shown)>MOVE_THRESHOLD:
                    self.shown=quantize(candidate)
                    self.history=deque(list(self.pending)[-5:],maxlen=56)
                    self.settle=t+5.0
                self.pending.clear()
        else:
            self.pending.clear()
        self.history.append((t,p))
        while t-self.history[0][0]>7.0:self.history.popleft()
        samples=[m[1] for m in self.history]
        slow=middle(samples)
        fast=middle(samples[-3:])
        # A stationary indoor target must not drift with detector box jitter.
        # Require sustained displacement before changing the displayed point.
        if (len(samples)>=5 and distance(fast,self.shown)>.060 and
            all(distance(p,self.shown)>.045 for p in samples[-5:]) and
            distance(fast,self.shown)>MOVE_THRESHOLD):
            self.shown=quantize(fast)
            self.history=deque(list(self.history)[-5:],maxlen=56)
            self.settle=t+5.0
        self.until=t+HOLD_MS/1000
        self.last_capture=t
        return True

    def update(self,record,now):
        if self.shown is not None and now>=self.until:self.reset()
        reason=record.get('error') or record.get('reason','offline')
        # A single inference/depth/format error is a short outage. Clearing on
        # that first error was the source of the observed coordinate flashes.
        if reason == 'busy':
            self.reset()
        age=record.get('age',99999)
        stamp=record.get('stamp')
        raw=record.get('xy')
        sample=None
        accepted=False
        capture=now-age/1000
        if raw and reason=='measured':
            if (not record.get('sensor_clock') or not stamp or stamp==self.last_stamp
                or capture<=self.last_capture or not 0<=age<LIVE_MS):
                reason='stale_point'
            elif not all(map(math.isfinite,raw)) or math.hypot(*raw)>5.4:
                reason='depth_range'
            else:
                # The shared patch solver already reports metres in the body plane.
                sample=list(raw) if record.get('shared_range') else [p*self.scale for p in raw]
                accepted=self.accept(capture,sample)
                self.last_stamp=stamp
                if not accepted:reason='acquiring'
        if self.shown is not None and not accepted:reason='held'
        if self.shown is None and reason=='measured':reason='acquiring'
        return dict(reason=reason,xy=self.shown,ttl=max(0,int((self.until-now)*1000)),
                    accepted=accepted,sample=sample,stamp=stamp,age=age,
                    boxes=[h['box'] if h else None for h in record.get('eyes',[None,None])],
                    matches=record.get('matches',[[],[]]))
