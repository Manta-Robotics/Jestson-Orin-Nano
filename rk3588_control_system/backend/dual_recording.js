import { SegmentedRecording } from './segmented_recording.js';

// Keep the original stereo path and API key for 01, including archived files.
const cameras = {
  stereo: { label: '01 左侧副双目', port: 8098, env: 'MANTA_STEREO_RECORDING_PORT' },
  stereo_main: { label: '02 主双目', port: 18092, env: 'MANTA_STEREO_MAIN_RECORDING_PORT' },
  stereo_right: { label: '03 右侧副双目', port: 18093, env: 'MANTA_STEREO_RIGHT_RECORDING_PORT' }
};

export const stereoSources = Object.keys(cameras);

export function createStereoRecorders(directories, options, log, env = process.env) {
  const recorders = {};
  for (const [source, camera] of Object.entries(cameras)) {
    const port = Number(env[camera.env] ?? camera.port);
    if (!Number.isInteger(port) || port <= 0 || port > 65535) continue;
    recorders[source] = new SegmentedRecording({
      ...options, directory: directories[source], segmentSeconds: 300,
      input: 'http://127.0.0.1:' + port + '/record.mjpg', codec: 'libx264', bitrate: '8M',
      // Bound MJPEG decoding and pixel conversion per stereo stream. The
      // encoder's existing thread limit only applies after the input.
      inputArgs: ['-threads', '1', '-filter_threads', '1', '-use_wallclock_as_timestamps', '1'],
      outputArgs: ['-preset', 'ultrafast', '-pix_fmt', 'yuv420p', '-vsync', 'vfr', '-g', '60', '-threads', '2'],
      log: message => log('STEREO_REC', camera.label + ' ' + message)
    });
  }
  return recorders;
}

export class RecordingGroup {
  constructor(gimbal, recorders) {
    this.gimbal = gimbal;
    this.recorders = recorders;
    this.revision = 0;
  }

  state() {
    const gimbal = this.gimbal.state();
    const states = {};
    const errors = [gimbal.error];
    for (const source of stereoSources) {
      const state = states[source] = this.recorders[source]?.state() ?? null;
      const error = state?.error || (state?.phase === 'stopped' && state.current?.segmentCount === 0
        ? '未保存可播放的视频片段' : null);
      if (error) errors.push(cameras[source].label + '录像：' + error);
    }
    const all = [gimbal, ...Object.values(states).filter(Boolean)];
    const active = all.some(s => s.active);
    const requested = all.find(s => s.desired);
    // A disconnected camera retries independently. Keep REC visible for the others.
    const phase = all.some(s => s.phase === 'stopping') ? 'stopping'
      : active ? 'recording' : (requested || gimbal).phase;
    return { ...gimbal, ...states, phase, desired: Boolean(requested), active,
      revision: this.revision, error: errors.filter(Boolean).join(' / ') || null };
  }

  async start({ name }) {
    const current = this.state();
    if (current.desired) return { alreadyRunning: true, state: current };
    const result = this.gimbal.start({ name });
    if (result.alreadyRunning) return result;
    if (!result.state.desired) throw new Error(result.state.error || 'A8 云台录像启动失败');
    try {
      for (const [source, recorder] of Object.entries(this.recorders)) {
        const { state } = recorder.start({ name: source + '_' + name });
        if (!state.desired) throw new Error(state.error || cameras[source].label + '录像启动失败');
      }
    } catch (error) {
      await this.stop();
      throw error;
    }
    return { alreadyRunning: false, state: this.state() };
  }

  async stop(options) {
    await Promise.all([this.gimbal, ...Object.values(this.recorders)].map(r => r.stop(options)));
    return this.state();
  }

  resume() {
    const resume = this.gimbal.state().desired;
    for (const recorder of Object.values(this.recorders)) {
      if (resume) recorder.resume();
      else void recorder.stop();
    }
    this.gimbal.resume();
  }
}

// Compatibility with callers using the original two-recorder constructor.
export class DualRecording extends RecordingGroup {
  constructor(gimbal, stereo) {
    super(gimbal, stereo ? { stereo } : {});
  }
}
