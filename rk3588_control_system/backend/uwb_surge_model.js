// Effective forward response fitted to 2026-12-16 segments 07/12. It is
// not a navigation fix, a thrust limit, or a declaration of maximum speed.
export const surgeModel = Object.freeze({
  neutralUs: 1500, maxUs: 1900, fullMps: 1.3065, lagS: 0.6546,
  pilotDeadbandPercent: 7.5, maxAgeMs: 250
});
const clamp = (n, lo, hi) => Math.min(hi, Math.max(lo, n));

export function pwmFeedback(motors, now) {
  const { neutralUs, maxUs, fullMps, maxAgeMs } = surgeModel;
  if (!Number.isFinite(now)) return null;
  const pair = [motors?.left, motors?.right];
  if (!pair.every(m => Number.isInteger(m?.outputPwm) && m.outputPwm >= neutralUs && m.outputPwm <= maxUs
    && Number.isFinite(m.outputUpdatedAt) && m.outputUpdatedAt <= now && now - m.outputUpdatedAt <= maxAgeMs)
    || pair[0].outputUpdatedAt !== pair[1].outputUpdatedAt) return null;
  const duty = ((pair[0].outputPwm + pair[1].outputPwm) / 2 - neutralUs) / (maxUs - neutralUs);
  return { at: pair[0].outputUpdatedAt, duty, steadyMps: fullMps * duty };
}

export function advanceSurge(speed, steady, dt) {
  const alpha = -Math.expm1(-clamp(dt, 0, 0.25) / surgeModel.lagS);
  return speed + alpha * (steady - speed);
}

// Only for steady, forward travel. Pilot deadband is already removed from
// the servo feedback, so apply it only in the inverse mapping.
export function pilotForSpeed(mps) {
  const { fullMps, pilotDeadbandPercent: dz } = surgeModel;
  return mps > 0 ? dz + (100 - dz) * Math.min(1, mps / fullMps) : 0;
}
