import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';
import { createA8SampleId } from '../backend/a8_sample_id.js';
import { ExperimentLive } from '../backend/experiment_live.js';
import { acceptGimbal } from '../backend/experiment_sources.js';
import { SiyiGimbal } from '../backend/siyi_gimbal.js';
import { StationCoordinator } from '../backend/cinematography_coordination.js';
import { RearFollowObserver } from '../backend/uwb_rear_follow.js';
import { rearGoal } from '../backend/cinematography_drive.js';

// Exercise the server's actual packet callback without opening any devices.
function logger() {
  let ms = 10000;
  const records = [];
  const live = new ExperimentLive({ boot: 'fixture', clock: () => BigInt(ms) * 1000000n,
    journal: (kind, sample) => { if (kind === 'sample') records.push(sample); } });
  const ctx = {
    IS_SIYI: true, HARDWARE_FEEDBACK_TIMEOUT_MS: 3000, createA8SampleId, acceptGimbal,
    experimentLive: live, experimentCalibration: {}, cameraRecorder: null, gimbalStream: {},
    gimbalState: {}, gimbalLinkHealth: {}, acceptGimbalFeedback: () => {}, siyiGimbal: new SiyiGimbal(),
    decodeSiyiPackets: packet => ({ packets: [packet], remainder: null })
  };
  ctx.siyiGimbal.mounting = 1;
  const server = readFileSync(new URL('../backend/server.js', import.meta.url), 'utf8');
  const callback = server.match(/^const a8SampleId = [^]*?^function parseGimbalFeedbackFrames\(\) [^]*?^}/m)[0];
  const parse = vm.runInNewContext(callback + '\nparseGimbalFeedbackFrames', ctx);
  return { live, records, receive(sequence, yawTenths, elapsed = 100, reopen = false) {
    ms += elapsed;
    if (reopen) ctx.gimbalStream = {};
    const payload = Buffer.alloc(12);
    payload.writeInt16LE(yawTenths, 0);
    ctx.gimbalFeedbackParseBuffer = { command: 0x0d, control: 2, sequence, payload };
    parse();
  } };
}

test('A8 retained across a reset without renewing genuine retransmissions', () => {
  const { receive, records, live } = logger();
  receive(8, 15);
  receive(9, 21);
  receive(8, 15);
  assert.equal(records.length, 2);
  assert.equal(live.samples.get('gimbal'), records[1]);
  receive(8, 413);
  receive(8, 413, 100, true);
  receive(8, 413, 3001);
  receive(65535, 12);
  receive(0, 12);
  receive(0, 12);
  assert.equal(records.length, 7);
  assert.equal(new Set(records.map(r => r.sample_id)).size, 7);
  assert.equal(live.ingest(records[2]), false);
  assert.equal(records.length, 7);
});

test('A8 second pass retains all 4824 measurements on the same UDP socket', () => {
  const { receive, records } = logger();
  for (let seq = 8; seq <= 6433; ++seq) if (seq !== 4824) receive(seq, 15);
  assert.equal(records.length, 6425);
  for (let seq = 1; seq <= 4824; ++seq) receive(seq, seq === 252 ? 413 : 15);
  assert.equal(records.length, 6425 + 4824);
  assert.equal(new Set(records.map(r => r.sample_id)).size, records.length);
  assert.ok(Math.abs(records[6425 + 251].values.gimbal_yaw_deg - 41.3) < 1e-6);
});

function coordinator(sign) {
  const c = new StationCoordinator(RearFollowObserver,
    { uwbTimeoutMs: 450, followingDistanceM: 0.5, bearingDeadbandDeg: 6 },
    { track_max_accel_dps2: 8, track_brake_accel_dps2: 80 });
  const decision = { mode: 'move', intentId: 0, radialMps: 0.3 };
  const az = sign * 89;
  const ne = k => ({ north: -k * Math.cos(az * Math.PI / 180), east: -k * Math.sin(az * Math.PI / 180) });
  return { c, sample(t, pan, age = 0) {
    const now = 10000 + t;
    const state = { measurementAt: now, bearingDeg: az, distanceM: 3, offset: ne(3), acquisitionYawDeg: 0 };
    c.observe(now, state, { yaw: 0, yawRateDegS: 0, updatedAt: now }, sign * pan, age, decision);
    c.request(decision);
    c.station(ne(3.2), state, rearGoal);
    return c.audit;
  } };
}

test('20 Hz controller uses one pan derivative per 10 Hz sample, both sides', () => {
  for (const sign of [-1, 1]) {
    const { sample } = coordinator(sign);
    for (let i = 0; i < 18; i++) {
      const r = sample(50 * i, 72 + 2.4 * Math.floor(i / 2), 50 * (i % 2));
      assert.equal(r.headroomSide, i < 2 ? 0 : sign);
      if (i >= 2) assert.ok(Math.abs(r.effectiveHeadingErrorDeg - sign * 89) < 1e-6);
    }
    assert.equal(sample(900, 91.2).headroomSide, 0);
  }
});

test('pan derivative ignores reordering and expires on invalid, stale and reset paths', () => {
  const { c, sample } = coordinator(1);
  sample(0, 72);
  assert.equal(sample(100, 74.4).headroomSide, 1);
  assert.equal(sample(150, -90, 100).headroomSide, 1);
  assert.equal(sample(400, 74.4, 300).headroomSide, 1);
  assert.equal(sample(401, 74.4, 301).headroomSide, undefined);
  assert.equal(sample(450, 85).headroomSide, 0);
  assert.equal(sample(550, 88).headroomSide, 1);
  assert.equal(sample(600, NaN).headroomSide, undefined);
  assert.equal(sample(650, 99).headroomSide, 0);
  assert.equal(sample(750, 102).headroomSide, 1);
  c.reset();
  assert.equal(sample(800, 104).headroomSide, 0);
});
