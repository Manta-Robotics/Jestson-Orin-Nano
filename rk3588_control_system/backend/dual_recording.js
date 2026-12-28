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

// Keep channel-level truth separate from the aggregate used by older dashboards.
export function recordingChannelState(s, source) {
  if (!s) return null;
  const phase = ({ stopping:'finalizing', stopped:'ready', recovering:'starting', suspended:'idle' })[s.phase] || s.phase;
  const error = s.error || (s.phase === 'stopped' && s.current?.segmentCount === 0 ? '未保存可播放的视频片段' : null);
  return { ...s, phase, source, error, elapsed_ms:s.current?.elapsedMs ?? null,
    reason:s.reason || (error ? {code:'RECORD_FAILED',message:error} : null),
    // Only the A8 recorder generates aligned clip indices.
    ...(source === 'gimbal' ? {} : {clip_id:null, clip_no:null, index_state:'none'}) };
}

export class RecordingGroup {
  constructor(gimbal, recorders) {
    this.gimbal = gimbal;
    this.recorders = recorders;
    this.revision = 0;
  }
  get(source) {
    if (source === 'gimbal') return this.gimbal;
    return stereoSources.includes(source) && Object.hasOwn(this.recorders, source) ? this.recorders[source] : null;
  }
  state() {
    const gimbal = this.gimbal.state();
    const channels = {gimbal:recordingChannelState(gimbal,'gimbal')};
    const legacy = {};
    for (const source of stereoSources) {
      const raw = this.get(source)?.state() ?? null;
      legacy[source] = raw;
      channels[source] = recordingChannelState(raw,source);
    }
    const all = Object.values(channels).filter(Boolean);
    const selected = all.find(s=>s.active) ?? all.find(s=>s.desired)
      ?? all.find(s=>s.phase==='finalizing') ?? channels[this.lastChanged] ?? channels.gimbal;
    const desired = all.some(s=>s.desired);
    const active = all.some(s=>s.active);
    const error = all.filter(s=>s.error).map(s=>(cameras[s.source]?.label ?? 'A8')+' '+s.error).join(' / ') || null;
    return { ...selected, ...legacy, channels, instanceId:gimbal.instanceId, revision:this.revision,
      phase:active?'recording':desired?'starting':selected.phase, desired, active, error };
  }
  async start({ source='gimbal', name } = {}) {
    const recorder = this.get(source);
    if (!recorder) throw new Error('录像来源不可用');
    const now = recorder.state();
    if (now.phase==='stopping') throw new Error('当前通道正在封装');
    if (now.desired) return {alreadyRunning:true,state:this.state()};
    const {state, alreadyRunning} = recorder.start({
      name:source==='gimbal' ? name : source+'_'+(name || Date.now()),
      independent:true
    });
    if (!state.desired) throw new Error(state.error || '录像启动失败');
    return {alreadyRunning:Boolean(alreadyRunning),state:this.state()};
  }
  async stop({ source, ...options }={}) {
    if (source !== undefined) {
      const recorder=this.get(source);
      if (!recorder) throw new Error('录像来源不可用');
      await recorder.stop(options);
    } else {
      const results = await Promise.allSettled([this.gimbal, ...Object.values(this.recorders)]
        .map(async r => r.stop(options)));
      const failure = results.find(r => r.status === 'rejected');
      if (failure) throw failure.reason;
    }
    return this.state();
  }
  resume() {
    const resumeA8 = this.gimbal.state().desired;
    const oldGroup = resumeA8 && this.gimbal.session?.independent !== true;
    for (const r of Object.values(this.recorders)) {
      if (!r.state().desired) continue;
      // Older releases left stereo children orphaned when A8 had been stopped.
      if (r.session?.independent === true || oldGroup) r.resume();
      else void r.stop();
    }
    if (resumeA8) this.gimbal.resume();
  }
}

// Serialize conflicting commands per channel. A8 discovery must not block stereo,
// and stopping one channel must not issue a command to the A8 TF card.
export class RecordingControls {
  constructor(group, hooks) {
    this.group=group;
    this.hooks=hooks;
    this.starting=new Map();
    this.stopping=new Map();
  }
  pending(source) {
    return this.starting.has(source) || this.stopping.has(source) || this.stopping.has('*');
  }
  async start(source, body={}) {
    if (!this.group.get(source)) throw new RangeError('录像来源不可用');
    if (this.stopping.has('*') || this.stopping.has(source)) throw new Error('录像正在封装');
    const previous=this.starting.get(source);
    if (previous) {
      await previous;
      return {alreadyRunning:true, protocol:null,streamProfile:null};
    }
    if (this.group.get(source).state().desired) return {alreadyRunning:true,protocol:null,streamProfile:null};
    const work=Promise.resolve().then(async()=>{
      const info=source==='gimbal' ? await this.hooks.beforeA8(body) : {};
      let result;
      try {
        result=await this.group.start({source,name:body.name||this.hooks.timestamp()});
        if (source==='gimbal') this.hooks.afterA8();
      } catch (error) {
        // Undo the camera-side request even if local storage refused to start.
        if (source==='gimbal') {
          try { await this.shutdown(source,true); }
          catch (rollback) { throw new AggregateError([error,rollback],error.message+' / '+rollback.message); }
        }
        throw error;
      }
      return {alreadyRunning:result.alreadyRunning,protocol:info.protocol??null,streamProfile:info.streamProfile??null};
    });
    this.starting.set(source,work);
    try { return await work; } finally { this.starting.delete(source); }
  }
  async shutdown(source, stopCamera) {
    let protocol=null, failure=null;
    if (stopCamera) {
      try { protocol=await this.hooks.stopA8(); } catch (e) { failure=e; }
    }
    try { await this.group.stop({source}); } catch (e) { failure??=e; }
    if (stopCamera) {
      try { await this.hooks.finishA8(); } catch (e) { failure??=e; }
    }
    if (failure) throw failure;
    return {protocol};
  }
  async stop(source) {
    if (source!==undefined && !this.group.get(source)) throw new RangeError('录像来源不可用');
    const key=source??'*';
    const existing=this.stopping.get('*') || this.stopping.get(key);
    if (existing) return existing;
    const starts=source===undefined ? [...this.starting.values(),...this.stopping.values()] : [this.starting.get(key)];
    const work=Promise.allSettled(starts).then(async()=>{
      const a8=source===undefined||source==='gimbal';
      const stopCamera=a8&&(this.group.gimbal.state().desired||this.hooks.tfActive());
      return this.shutdown(source,stopCamera);
    });
    this.stopping.set(key,work);
    try {return await work;} finally {this.stopping.delete(key);}
  }
}

// Compatibility with callers using the original two-recorder constructor.
export class DualRecording extends RecordingGroup {
  constructor(gimbal, stereo) { super(gimbal, stereo ? {stereo} : {}); }
}
