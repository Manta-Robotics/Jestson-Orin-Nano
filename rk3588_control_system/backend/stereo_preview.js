import { open } from 'node:fs/promises';

const MAX_AGE_MS = 1000;
const FILE = '/run/manta-stereo/stereo-points.json';

// Input is the atomic frame published by the Jetson. Keep fixed left/main/right
// slots. Never send image bytes, detector boxes or stale coordinates.
export function coordinates(rows, now, since = 0) {
  if (!Array.isArray(rows) || rows.length !== 3) return null;
  const age_ms = rows.map(row => {
    if (!Number.isSafeInteger(row?.ts) || row.ts < since) return null;
    const age = now - row.ts;
    return age >= 0 && age < MAX_AGE_MS ? age : null;
  });
  const points = rows.map((row,i) => {
    if (age_ms[i] === null || !row.xy) return null;
    const {x, y} = row.xy;
    if (!Number.isFinite(x) || !Number.isFinite(y) || Math.hypot(x,y) > 5.4) return null;
    return {x, y};
  });
  return {points, age_ms};
}

// Registered behind the existing controlAccess middleware in server.js.
export function installStereoPreview(app, { tasks, filename = FILE }) {
  function snapshot() {
    const task = tasks.getTask();
    const mode = task.target_type ? 'auto' : task.manual_points_since_ms != null ? 'manual' : 'off';
    return { mode, target: task.target_type, enabled: mode === 'manual' || task.target_type === 'vessel',
      since_ms: task.manual_points_since_ms ?? task.requested_at_ms };
  }

  // Only the authenticated control page may create or refresh the lease.
  app.post('/api/stereo/points/manual', (req, res) => {
    const { action, id } = req.body || {};
    if (!['start', 'renew', 'stop'].includes(action) || typeof id !== 'string' || !/^[a-f0-9]{32}$/.test(id))
      return res.status(400).json({ success: false, message: '无效的临时查看请求' });
    if (!tasks.setManualPoints(action, id))
      return res.status(409).json({ success: false, message: '视觉任务已接管或临时查看已结束', ...snapshot() });
    return res.json({ success: true, ...snapshot() });
  });
  app.get('/api/stereo/preview.jpg', (_req,res) => res.set('Cache-Control','no-store').status(410).end());
  app.get('/api/stereo/points', async (_req, res, next) => {
    res.set('Cache-Control', 'private, no-store');
    const mode = snapshot();
    const empty = () => res.json({ ...snapshot(), points: [null,null,null], age_ms: [null,null,null] });
    if (!mode.enabled) return empty();
    let file;
    try {
      file = await open(filename, 'r');
      const info = await file.stat();
      const elapsed = Date.now() - Math.floor(info.mtimeMs);
      if (!info.isFile() || info.size < 1 || info.size > 2048 || elapsed < 0 || elapsed > MAX_AGE_MS) {
        return empty();
      }
      const data = coordinates(JSON.parse(await file.readFile('utf8')), Date.now(), mode.since_ms);
      const current = snapshot();
      return data && current.mode === mode.mode && current.since_ms === mode.since_ms
        ? res.json({ ...mode, ...data }) : empty();
    } catch (error) {
      if (error.code === 'ENOENT' || error instanceof SyntaxError) return empty();
      return next(error);
    } finally {
      if (file) await file.close();
    }
  });
}
