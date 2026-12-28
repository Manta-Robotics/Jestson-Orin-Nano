import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import os from 'node:os';
import path from 'node:path';
import { Writable } from 'node:stream';
import { finished } from 'node:stream/promises';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import { installExperimentHistory } from '../backend/experiment_history.js';

async function fixture(t) {
  const directory = await fs.mkdtemp(path.join(os.tmpdir(), 'history-stream-'));
  t.after(() => fs.rm(directory, { recursive: true, force: true }));
  return directory;
}

function request(root, directory) {
  const routes = new Map();
  installExperimentHistory({ get: (route, fn) => routes.set(route, fn) },
    { projectRoot: root, loggerConfig: { directory } });
  const parts = [], headers = {};
  // Force backpressure without opening a listener or touching the real journal.
  const response = new Writable({
    highWaterMark: 16,
    write(block, encoding, done) { parts.push(block); setImmediate(done); }
  });
  response.set = (name, value) => { headers[name] = value; };
  response.attachment = value => { headers.attachment = value; };
  response.status = value => { headers.status = value; return response; };
  response.json = value => response.end(JSON.stringify(value));
  const completion = finished(response);
  routes.get('/api/experiments/sessions/:id/files/:kind')(
    { query: {}, params: { id: 'session_test', kind: 'overview' } }, response);
  return { completion, headers, parts };
}

test('history route bounds the Python download by the committed offset', async t => {
  const directory = await fixture(t);
  const root = fileURLToPath(new URL('..', import.meta.url));
  const session = path.join(directory, 'session_test');
  await fs.mkdir(session);
  const data = 'a,b\r\n'.repeat(60000);
  await fs.writeFile(path.join(session, 'manifest.json'), JSON.stringify({ schema_version: 2 }));
  await fs.writeFile(path.join(session, 'state_overview.csv'), data + 'uncommitted');
  await fs.writeFile(path.join(session, 'commit.json'), JSON.stringify({ offsets: { 'state_overview.csv': data.length } }));
  const { completion, headers, parts } = request(root, directory);
  await completion;
  assert.equal(headers.attachment, 'state_overview.csv');
  assert.equal(headers['Content-Length'], String(data.length));
  assert.equal(Buffer.concat(parts).toString(), data);
  await fs.truncate(path.join(session, 'state_overview.csv'), data.length - 1);
  const failed = request(root, directory);
  await failed.completion;
  assert.equal(failed.headers.status, 500);
  assert.equal(JSON.parse(Buffer.concat(failed.parts)).code, 'HISTORY_UNAVAILABLE');
});

test('truncated and overlong responses abort instead of completing', async t => {
  const root = await fixture(t);
  const scripts = path.join(root, 'scripts', 'experiment_logger');
  await fs.mkdir(scripts, { recursive: true });
  for (const body of ['ab', 'abcd']) {
    const header = { success: true, data: { csv: 'events.csv', bytes: 3 } };
    const reply = JSON.stringify(header) + '\n' + body;
    await fs.writeFile(path.join(scripts, 'history_query.py'), 'import sys\nsys.stdout.write(' + JSON.stringify(reply) + ')\n');
    const { completion, parts } = request(root, root);
    await assert.rejects(completion, /Incomplete history data|Excess history data/);
    assert.ok(Buffer.concat(parts).length <= 3);
  }
});
