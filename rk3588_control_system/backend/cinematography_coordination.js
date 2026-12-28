// Stonefish station-selection v2. Angles are relative to the bow, right positive.
// This adapter can change a virtual point. It has no propulsion interface.
const TRIGGER_DEG = 120, RELEASE_DEG = 110, PREVIEW_S = 1;
const RADIUS_M = 4, WARN_M = 4.75, MAX_M = 5;

export class StationCoordinator {
  constructor(Observer, config, axis) {
    this.Observer = Observer;
    this.c = config;
    this.braking = Math.min(axis.track_brake_accel_dps2, axis.track_max_accel_dps2);
    if (!Number.isFinite(this.braking) || this.braking <= 0) throw Error('Missing yaw braking envelope');
    this.reset();
  }

  reset(keepIntent = false) {
    this.observer = new this.Observer();
    this.prev = null;
    this.side = 0;
    this.recover = false;
    this.interrupted = false;
    this.trimmed = false;
    if (!keepIntent) this.intent = null;
    this.audit = {};
  }

  observe(now, state, attitude, pan, panAgeMs, decision) {
    // Use the original follow observer on actual UWB. Its derivative must
    // never be mixed with the PD's separate observer of the virtual point.
    // The observer projects yaw at "now" back to the UWB timestamp.
    // Bring the timestamped attitude forward first, using the same rate
    // as preflight. The actual measurement time and age gates stay intact.
    const yawNow = attitude.yaw + attitude.yawRateDegS * (now - attitude.updatedAt) / 1000;
    const sample = this.observer.update(this.c, {
      at: state.measurementAt, distance: state.distanceM, bearing: state.bearingDeg,
      yaw: yawNow, yawRate: attitude.yawRateDegS, now
    });
    const upper = state.distanceM + PREVIEW_S * Math.max(0, sample.rate);
    // Release once back inside the warning band. A moving subject may
    // keep the unmodified follower just outside the 4 m recovery point.
    const close = state.distanceM <= WARN_M && sample.rate <= .05;
    const mode = decision?.mode;
    // Once the measured limit is crossed, the exception belongs to the
    // separation event, not to a particular PPO intent. A forecast alone
    // may adjust MOVE but cannot turn on the motors during a world hold.
    if (close) this.recover = false;
    if (state.distanceM > MAX_M) this.recover = true;
    this.interrupted = mode === 'world_hold' && this.recover;
    const advancing = mode === 'move' && (decision.radialMps !== 0 || decision.tangentialMps !== 0);
    this.preview = advancing && !this.recover && upper >= WARN_M;
    if (decision?.intentId !== this.intent?.id) this.trimmed = false;
    if ((mode === 'relative_hold' || (mode === 'move' && !advancing)) && this.recover) this.trimmed = true;
    this.bearing = state.bearingDeg;
    this.range = state.distanceM;
    this.audit = { upperRangeM: upper, rangeRecovery: this.recover, rangePreview: this.preview, worldInterrupted: this.interrupted };
    if (!Number.isFinite(pan) || !Number.isFinite(panAgeMs) || panAgeMs > 300 || panAgeMs < 0) {
      this.side = 0;
      this.prev = null;
      return;
    }
    const at = now - panAgeMs;
    const previous = this.prev;
    // A control tick between two feedback packets provides no new evidence
    // of a stop. Hold the last valid derivative without refreshing its age.
    if (!previous || at > previous.at) {
      const rate = previous && at - previous.at <= 300
        ? (pan - previous.pan) * 1000 / (at - previous.at) : 0;
      this.prev = { at, pan, rate };
    }
    const { pan: measuredPan, rate: panRate } = this.prev;
    // Project the joint travel needed to keep the line of sight, including
    // the stopping angle. Only observed motion enters this calculation.
    const demand = sample.sightRate - attitude.yawRateDegS;
    const extent = sign => {
      const outward = Math.max(0, sign * panRate, sign * demand);
      return sign * measuredPan + outward * PREVIEW_S + outward ** 2 / (2 * this.braking);
    };
    const right = extent(1), left = extent(-1);
    if (this.side && this.side * measuredPan <= RELEASE_DEG && this.side * panRate <= 0) this.side = 0;
    if (!this.side && Math.max(right, left) >= TRIGGER_DEG) this.side = right >= left ? 1 : -1;
    Object.assign(this.audit, { projectedRightDeg: right, projectedLeftDeg: left, headroomSide: this.side });
  }

  request(d) {
    // The follower requires a new execution ID on a mode transition. Keep
    // raw IDs, the model's history and its observation clock independent.
    const prev = this.intent;
    if (!d || !Number.isSafeInteger(d.intentId) || d.intentId < 0 ||
        (prev && (d.intentId < prev.id || (d.intentId === prev.id && d.mode !== prev.mode))))
      return null;
    const mode = this.interrupted ? 'relative_hold' : d.mode;
    const changed = !prev || prev.id !== d.intentId || prev.effective !== mode;
    const seq = prev ? prev.seq + Number(changed) : 0;
    this.intent = { id: d.intentId, mode: d.mode, effective: mode, seq, radial: d.radialMps,
      zeroMove: d.mode === 'move' && d.radialMps === 0 && d.tangentialMps === 0 };
    this.audit.executionIntentId = seq;
    return { ...d, mode, intentId: seq };
  }

  // Apply the same outward radius limit to the next integration step.
  // Do not feed temporary pan corrections into the station or relatch a hold.
  nextReference(nominal) {
    if (this.intent.mode !== 'move' || this.intent.radial <= 0) return nominal;
    const radius = Math.hypot(nominal.north, nominal.east);
    if (radius <= RADIUS_M || !Number.isFinite(radius)) return nominal;
    const k = RADIUS_M / radius;
    return { north: nominal.north * k, east: nominal.east * k };
  }

  station(nominal, state, rearGoal) {
    const yaw = state.acquisitionYawDeg;
    const goalFor = q => rearGoal(q, state.offset, yaw, this.c.followingDistanceM);
    const raw = goalFor(nominal);
    const radius = Math.hypot(nominal.north, nominal.east);
    const scale = (q, k) => ({north:q.north*k, east:q.east*k});
    const reasons = [];
    let point = nominal;
    if (this.intent.mode === 'relative_hold' || this.intent.zeroMove) {
      // Retain the latched direction, including after recovery. A new
      // intent (or a protective reset) captures a fresh actual offset.
      if (this.trimmed && radius > RADIUS_M) {
        point = scale(nominal, RADIUS_M / radius);
        reasons.push('relative_radius');
      }
    } else if ((this.recover || this.preview) && this.range > RADIUS_M) {
      point = scale(state.offset, RADIUS_M / this.range);
      reasons.push(this.interrupted ? 'world_range' : 'range');
    } else if (this.intent.mode === 'move' && radius > RADIUS_M && this.intent.radial > 0) {
      point = this.nextReference(nominal);
      reasons.push('radius');
    }

    const selected = goalFor(point);
    const heading = selected.bearingDeg;
    const crossesStop = this.audit.headroomSide !== undefined
      && Math.abs(this.bearing) >= 90 && this.bearing * heading < 0
      && Math.abs(this.bearing - heading) >= TRIGGER_DEG;
    // During a turn the virtual waypoint may be directly astern even
    // though the sight line is unambiguous. The final point must still
    // pass the original stern veto and the measured braking check.
    const stern = Math.abs(heading) >= 180 - this.c.bearingDeadbandDeg;
    if (selected.errorM > 0 && (crossesStop ||
        (this.side && (stern || this.side * heading < this.side * this.bearing)))) {
      point = scale(state.offset, 1 - selected.errorM / this.range);
      reasons.push(this.side ? 'pan' : 'turn');
    }
    // Preserve an inward exclusion violation even when a pan or distance
    // correction would otherwise hide it. stopDrive clears its own anchor,
    // so retain the nominal point here for the diagnostic record.
    if (this.intent.radial < 0 && radius < state.minRange + state.uncertainty) {
      point = nominal;
      reasons.length = 0;
    }
    Object.assign(this.audit, {
      refN: nominal.north, refE: nominal.east,
      goalM: raw.distanceM, errorM: raw.errorM, headingErrorDeg: raw.bearingDeg,
      effectiveRefN: point.north, effectiveRefE: point.east,
      effectiveHeadingErrorDeg: goalFor(point).bearingDeg,
      goalAdjustment: reasons.join('+') || 'none'
    });
    return point;
  }
}
