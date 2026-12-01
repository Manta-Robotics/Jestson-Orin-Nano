// L2 reference adapter: measured camera RDF coordinates -> calibrated vessel FRD.
// No detector, depth estimator, frame capture or motor writer is hidden here.
import fs from 'node:fs';
import readline from 'node:readline';
import { randomUUID } from 'node:crypto';
import { pathToFileURL } from 'node:url';
import { PerceptionService } from '../backend/perception_service.js';

const finite = value => typeof value === 'number' && Number.isFinite(value);

export function validateCalibration(value) {
  const r = value?.rotation_body_from_camera, t = value?.translation_body_m;
  if (!value?.calibration_id || !Array.isArray(r) || r.length !== 3
      || r.some(row => !Array.isArray(row) || row.length !== 3 || !row.every(finite))
      || !Array.isArray(t) || t.length !== 3 || !t.every(finite))
    throw new Error('Provide measured calibration_id, 3x3 rotation_body_from_camera and translation_body_m');
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
    const dot = r[i].reduce((sum, v, k) => sum + v * r[j][k], 0);
    if (Math.abs(dot - (i === j ? 1 : 0)) > 1e-4) throw new Error('Calibration rotation must be orthonormal');
  }
  const determinant = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
    - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
    + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
  if (Math.abs(determinant - 1) > 1e-4) throw new Error('Calibration rotation must be right handed');
  return value;
}

export function stereoPacket(sample, calibration, { sensorId, modelId, targetType, streamEpoch, sequence }) {
  validateCalibration(calibration);
  if (!sample || !['detected', 'no_target'].includes(sample.status)) throw new Error('A measured detected/no_target frame is required');
  const packet = { schema_version: 1, source: 'stereo', sensor_id: sensorId, model_id: modelId,
    target_type: targetType, stream_epoch: streamEpoch, sequence,
    // Preserve acquisition time. Receipt or publication time cannot renew old data.
    captured_at_ms: sample.captured_at_ms, frame_id: sample.frame_id, status: sample.status,
    image: { width: sample.image?.width, height: sample.image?.height,
      bbox_xyxy_px: sample.status === 'detected' ? sample.image?.bbox_xyxy_px : null },
    model_confidence: sample.status === 'detected' ? sample.model_confidence : null, position: null };
  if (sample.status === 'detected' && sample.depth_valid === true) {
    const xyz = sample.xyz_camera_m;
    if (!Array.isArray(xyz) || xyz.length !== 3 || !xyz.every(finite) || xyz[2] <= 0)
      throw new Error('Valid depth requires measured camera RDF xyz with positive forward Z');
    const body = calibration.rotation_body_from_camera.map((row, i) =>
      row.reduce((sum, value, j) => sum + value * xyz[j], calibration.translation_body_m[i]));
    packet.position = { valid: true, frame: 'body_frd', forward_m: body[0], right_m: body[1],
      down_m: body[2], calibration_id: calibration.calibration_id };
    packet.diagnostics = { frame: 'camera_optical_rdf', xyz_camera_m: [...xyz], depth_m: xyz[2] };
  }
  return packet;
}

export async function main(args = process.argv.slice(2)) {
  if (args.includes('--help')) {
    console.log('node scripts/stereo_observation_producer.mjs --calibration measured.json --sensor stereo-front --model pink_cap_v1 --target swim_cap [--send http://127.0.0.1:3000/api/perception/observations] < measured.ndjson');
    console.log('Default: validate and print only. Each input line must contain captured_at_ms, frame_id, status, image, model_confidence, depth_valid, xyz_camera_m.');
    return;
  }
  const options = {};
  for (let i = 0; i < args.length; i += 2) {
    if (!['--calibration', '--sensor', '--model', '--target', '--send'].includes(args[i]) || !args[i + 1]) throw new Error('Invalid option; use --help');
    options[args[i].slice(2)] = args[i + 1];
  }
  if (!options.calibration || !options.sensor || !options.model || !['swimmer', 'swim_cap'].includes(options.target))
    throw new Error('Explicit calibration, sensor, model and target are required; use --help');
  if (options.send) {
    const endpoint = new URL(options.send);
    if (endpoint.protocol !== 'http:' || !['127.0.0.1', '[::1]'].includes(endpoint.hostname)
        || endpoint.pathname !== '/api/perception/observations' || endpoint.username || endpoint.password
        || endpoint.search || endpoint.hash) throw new Error('Send only to the local perception observations endpoint');
  }
  const calibration = validateCalibration(JSON.parse(fs.readFileSync(options.calibration, 'utf8')));
  const streamEpoch = randomUUID(), validator = new PerceptionService();
  let sequence = 0;
  for await (const line of readline.createInterface({ input: process.stdin, crlfDelay: Infinity })) {
    if (!line.trim()) continue;
    const packet = stereoPacket(JSON.parse(line), calibration, { sensorId: options.sensor, modelId: options.model,
      targetType: options.target, streamEpoch, sequence: sequence++ });
    const checked = validator.ingest(packet);
    if (!checked.ok) throw new Error(`${checked.code}: ${checked.message}`);
    if (options.send) {
      const response = await fetch(options.send, { method: 'POST', headers: { 'content-type': 'application/json' },
        body: JSON.stringify(packet), signal: AbortSignal.timeout(2000), redirect: 'error' });
      if (!response.ok) throw new Error(`Perception server rejected frame: ${response.status} ${await response.text()}`);
    }
    console.log(JSON.stringify(packet));
  }
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  main().catch(error => { console.error(error.message); process.exitCode = 1; });
}
