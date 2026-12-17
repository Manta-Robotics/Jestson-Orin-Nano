import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';

const html = fs.readFileSync(new URL('../frontend/mobile-preview-kimi-k26.html', import.meta.url), 'utf8');
const player = html.slice(html.indexOf('function closeGimbalReader('), html.indexOf('function updateVideoSpecs('));
const stop = html.slice(html.indexOf('function stopLiveGimbalStream('), html.indexOf('function refreshGimbalVideoStream('));
const multipart = fs.readFileSync(new URL('../frontend/js/gimbal-mjpeg-preview.js', import.meta.url), 'utf8');

test('track arrival waits for a presented frame; a stall closes WebRTC before MJPEG starts', async () => {
  const events = [], timers = new Map();
  let seq = 0, options, presented, mjpegActive=false;
  const video = { pause() {}, play: async () => {}, srcObject: null,
    requestVideoFrameCallback(cb) { presented = cb; return 1; }, cancelVideoFrameCallback() {} };
  const image = { removeAttribute() {} };
  const env = { state: { connected: true, view: 'device', transportMode: 'live' }, location: { hostname: 'device' },
    transport: null, gimbalStreamGeneration: 0, gimbalPreviewPath: null, gimbalFrameCallback: null,
    document: {hidden:false}, gimbalMjpegWatchdog: null, gimbalMjpegPreview: null, gimbalLastFrameCount: 0, gimbalWebrtcReader: null, gimbalWebrtcFallbackTimer: null,
    gimbalMjpegRetryTimer: null, gimbalWebrtcFallbackLogged: false, gimbalVideoStatus: '', gimbalVideoTransport: '',
    $: s => s==='#liveGimbalFeed' ? image : video, AbortController,
    setGimbalVideoState(status) { events.push(status); }, gimbalWebrtcUrl: () => '/whep',
    setTimeout(cb) { timers.set(++seq, cb); return seq; }, clearTimeout(id) { timers.delete(id); },
    addLog() {}, console: { warn() {} },
    MediaMTXWebRTCReader: class { constructor(o) { options=o; } close() { events.push('close-webrtc'); } },
    createGimbalMjpegPreview() {return {isActive:()=>mjpegActive, start() {mjpegActive=true;events.push('start-mjpeg');},stop(){mjpegActive=false;}};}
  };
  vm.runInNewContext(player+'\n'+stop+'\nstartLiveGimbalStream()',env);
  options.onTrack({ streams: [{}] });
  assert.deepEqual(events,['loading']);
  presented();
  assert.equal(events.at(-1),'live');
  timers.get(env.gimbalWebrtcFallbackTimer)();
  assert.ok(events.indexOf('close-webrtc') < events.indexOf('start-mjpeg'));
  assert.equal(env.gimbalPreviewPath,'mjpeg');
  options.onTrack({ streams: [{}] }); presented();
  vm.runInNewContext('startLiveGimbalStream()',env);
  assert.equal(events.filter(e => e==='live').length,1);
  assert.equal(events.filter(e => e==='start-mjpeg').length,1);
  vm.runInNewContext('stopLiveGimbalStream()',env);
  assert.equal(mjpegActive,false);
  assert.equal(events.at(-1),'offline');
  assert.equal(env.gimbalPreviewPath,null);
});

test('multipart frames are yielded only when their entire advertised body has arrived', async () => {
  const body=Buffer.concat([Buffer.from('--ffmpeg\r\nContent-Length: 5\r\n\r\n'), Buffer.from([255,216,1,255,217]),
    Buffer.from('\r\n--ffmpeg\r\nContent-Length: 6\r\n\r\n'),Buffer.from([255,216,2,3,255,217])]);
  const blobs=[];
  const stream=new ReadableStream({start(c){for(let i=0;i<body.length;i+=3)c.enqueue(body.subarray(i,i+3));c.close();}});
  const create = vm.runInNewContext(multipart+'\ncreateGimbalMjpegPreview',{Uint8Array,Blob,ReadableStream,AbortController,
    fetch:async()=>new Response(stream), URL:{createObjectURL(b){blobs.push(b);return 'blob:test';},revokeObjectURL(){}}});
  const end=await new Promise(resolve=>create({removeAttribute(){}},resolve).start('/stream'));
  assert.match(String(end),/ended/);
  const frames=await Promise.all(blobs.map(async b=>[...new Uint8Array(await b.arrayBuffer())]));
  assert.deepEqual(frames,[[255,216,1,255,217],[255,216,2,3,255,217]]);
});

