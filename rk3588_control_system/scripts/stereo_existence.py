"""Binary vessel existence, one instance per camera and task, keyed by ByteTrack ID."""
import math

# Nominal observation model for a *selected current-frame measurement*.
# Detector scores are kept separately. These are not calibrated YOLO probabilities.
PRIOR = .20
P_DETECT = .80
P_FALSE_ALARM = .10
CONFIRM = .85
RELEASE = .35
LIMIT = math.log(99.)
GAP_MS = 350
L0 = math.log(PRIOR / (1 - PRIOR))
HIT = math.log(P_DETECT / P_FALSE_ALARM)
MISS = math.log((1 - P_DETECT) / (1 - P_FALSE_ALARM))


def log_config(log):
    log.put('bayes_config', version=1, target='vessel', prior=PRIOR,
            p_detect=P_DETECT, p_false_alarm=P_FALSE_ALARM,
            confirm=CONFIRM, release=RELEASE, gap_ms=GAP_MS,
            max_abs_log_odds=LIMIT, hit_llr=HIT, miss_llr=MISS)


class ExistenceFilter:
    def __init__(self):
        self.reset()

    def reset(self):
        self.stamp = self.track = None
        self.log_odds = L0
        self.confirmed = False

    def _record(self, event, llr, reset=None):
        return dict(event=event, track_id=self.track, reset=reset, llr=round(llr, 7),
                    log_odds=round(self.log_odds, 7),
                    p_exist=round(1 / (1 + math.exp(-self.log_odds)), 7),
                    confirmed=self.confirmed, accepted=self.confirmed and event == 'hit')

    def skip(self, reason):
        # Unprocessed frames carry zero evidence and cannot export a measurement.
        return self._record(reason, 0.)

    def update(self, stamp_ms, track_id, hit):
        if not math.isfinite(stamp_ms) or stamp_ms <= 0:
            return self.skip('invalid_timestamp')
        if self.stamp is not None and stamp_ms <= self.stamp:
            return self.skip('duplicate')
        if hit and track_id is None:
            return self.skip('untracked')
        reason = None
        if self.stamp is None:
            reason = 'start'
        elif stamp_ms - self.stamp > GAP_MS:
            reason = 'gap'
        elif self.track != track_id:
            reason = 'track' if track_id is not None else 'lost'
        if reason:
            self.reset()
        self.stamp, self.track = stamp_ms, track_id
        llr = HIT if hit else MISS
        self.log_odds = max(-LIMIT, min(LIMIT, self.log_odds + llr))
        p = 1 / (1 + math.exp(-self.log_odds))
        self.confirmed = p > RELEASE if self.confirmed else p >= CONFIRM
        return self._record('hit' if hit else 'miss', llr, reason)
