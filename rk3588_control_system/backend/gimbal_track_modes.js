// Vision workers for new modes must emit the existing TARGET:/STATUS: JSON
// lines consumed by server.js. Keep unavailable modes explicit until their
// model adapters are supplied and verified on the device.
const MODES = Object.freeze({
  face: { available: true, lostMessage: 'CAN NOT FIND FACE' },
  swimmer: { available: true, lostMessage: 'can not find swimmer' },
  swim_cap: { available: false, lostMessage: 'CAN NOT FIND SWIM CAP' },
  vessel: { available: false, lostMessage: 'CAN NOT FIND VESSEL' },
  beacon: { available: true, lostMessage: 'UWB signal stale' }
});

const ALIASES = Object.freeze({ uwb: 'beacon', swimcap: 'swim_cap', cap: 'swim_cap', boat: 'vessel' });

export function normalizeGimbalTrackMode(value) {
  const raw = String(value ?? '').trim().toLowerCase();
  const mode = ALIASES[raw] || raw;
  return Object.hasOwn(MODES, mode) ? mode : null;
}

export function gimbalTrackModeCapabilities() {
  return Object.fromEntries(Object.entries(MODES).map(([mode, spec]) => [mode, spec.available]));
}

export function gimbalTrackModeAvailability(value) {
  const mode = normalizeGimbalTrackMode(value);
  if (!mode) return { ok: false, statusCode: 400, code: 'UNSUPPORTED_GIMBAL_TRACK_MODE', error: '不支持的云台跟踪模式' };
  if (!MODES[mode].available) return { ok: false, mode, statusCode: 409, code: 'GIMBAL_MODEL_NOT_CONFIGURED', error: mode === 'swim_cap' ? '泳帽跟踪模型待接入' : '船体跟踪模型待接入' };
  return { ok: true, mode };
}

export function gimbalTrackLostMessage(mode) {
  return MODES[normalizeGimbalTrackMode(mode)]?.lostMessage || 'Target unavailable';
}
