import { open } from 'node:fs/promises';
import { fuseViews, exposePoint } from './stereo_fusion.js';
import { installedRig } from './stereo_rig.js';

const MAX_AGE_MS = 1000;
const FILE = '/run/manta-stereo/stereo-points.json';

// The preview reader never advances follow state. Only one result leaves the API.
export function coordinates(rows, now, since = 0, rig=installedRig) {
  if (!Array.isArray(rows) || rows.length !== 3 || rig?.invalid) return null;
  const samples=rows.map((row,k)=>{
    if (!row || row.held || !Number.isFinite(row.ts) || row.ts<since) return null;
    let p;
    if (rig) {
      p=rig.transform(k+1,row.optical?.xyz_camera_m,row.optical?.rig_sha256);
      if (!p) return null;
    } else {
      const {x,y}=row.xy || {};
      if (![x,y].every(Number.isFinite) || Math.hypot(x,y)>5.4) return null;
      p={xy:[x,y]};
    }
    return {camera:k+1,ts:row.ts,...p};
  });
  const p=fuseViews(samples,now);
  return exposePoint({...p,estimated:!rig,calibration_id:rig?.id ?? 'planar-20261217'},now);
}

// Registered behind the existing controlAccess middleware in server.js.
export function installStereoPreview(app, { tasks, filename = FILE, readRig = () => null }) {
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
    const empty = () => res.json({ ...snapshot(), ...exposePoint(null,Date.now()) });
    if (!mode.enabled) return empty();
    if (mode.mode==='auto') {
      const output=readRig();
      if (output) return res.json({...mode,...output});
    }
    let file;
    try {
      file = await open(filename, 'r');
      const info = await file.stat();
      const elapsed = Date.now() - Math.floor(info.mtimeMs);
      if (!info.isFile() || info.size < 1 || info.size > 2048 || elapsed < 0 || elapsed > MAX_AGE_MS) {
        return empty();
      }
      const packet = JSON.parse(await file.readFile('utf8'));
      if (packet?.mode!==mode.mode || packet.since_ms!==mode.since_ms) return empty();
      const data = coordinates(packet.rows,Date.now(),mode.since_ms);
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
