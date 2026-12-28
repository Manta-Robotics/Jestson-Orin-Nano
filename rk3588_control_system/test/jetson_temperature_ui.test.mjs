import assert from 'node:assert/strict';
import test from 'node:test';
import fs from 'node:fs';
import vm from 'node:vm';

// Run only the display helpers, without starting the browser transport.
function loadHelpers(file, ...names) {
  const source = fs.readFileSync(new URL('../frontend/js/' + file, import.meta.url), 'utf8');
  const code = names.map((name) => {
    const match = source.match(new RegExp('function ' + name + '\\([^)]*\\) \\{[\\s\\S]*?\\n    \\}'));
    assert.ok(match, 'Missing ' + name + ' in ' + file);
    return match[0];
  }).join('\n');
  const scope = {};
  vm.runInNewContext(code, scope, { filename: file });
  return scope;
}

const { temperatureFromTelemetry } = loadHelpers('manta-app-transport.js', 'temperatureFromTelemetry');
const { formatTemp } = loadHelpers('page_overview.js', 'fmt', 'formatTemp');
const missing = [undefined, null, '', '   ', 'invalid', NaN, Infinity, -Infinity];

test('mobile FCU temperature preserves zero even with a warm Jetson', () => {
  for (const flightController of [0, 24.5, -3]) {
    assert.equal(temperatureFromTelemetry({ temperature: { flightController, hostBoard: 61 } }), flightController);
  }
});

test('missing FCU readings never show the Jetson temperature or a synthetic zero', () => {
  for (const telemetry of [undefined, null, {}, { temperature: null }, { temperature: { hostBoard: 61 } }]) {
    assert.equal(temperatureFromTelemetry(telemetry), null);
  }
  for (const flightController of missing) {
    assert.equal(temperatureFromTelemetry({ temperature: { flightController, hostBoard: 61 } }), null,
      'FCU reading ' + JSON.stringify(String(flightController)));
  }
});

test('overview distinguishes unavailable temperatures from zero degrees', () => {
  assert.equal(formatTemp(0), '0.0°C');
  assert.equal(formatTemp(24.5), '24.5°C');
  for (const value of missing) {
    assert.equal(formatTemp(value), '--', 'Temperature ' + JSON.stringify(String(value)));
  }
});

const server = fs.readFileSync(new URL('../backend/server.js', import.meta.url), 'utf8');
const detector = server.match(/function detectControlBoard\(\) \{[\s\S]*?\n\}/)[0];
test('recording host and status identify the device independently of the selected mode', () => {
  for (const [model, platform] of [
    ['NVIDIA Jetson Orin Nano Engineering Reference Developer Kit Super\0', 'jetson'],
    ['NVIDIA Jetson AGX Orin', 'jetson'], ['LubanCat-5', 'rk3588'],
    ['unknown board', 'host'], [null, 'host']
  ]) {
    const context = { fs: { readFileSync(path) {
      assert.equal(path, '/proc/device-tree/model');
      if (model == null) throw new Error('no device tree');
      return model;
    } } };
    const result = vm.runInNewContext(detector + '\ndetectControlBoard()', context);
    assert.equal(result.platform, platform);
    if (model?.includes('Nano')) assert.equal(result.name, 'NVIDIA Jetson Orin Nano');
  }
});
