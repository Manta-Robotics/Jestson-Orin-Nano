import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
const html=fs.readFileSync(process.env.CANDIDATE || new URL('../frontend/mobile-preview-kimi-k26.html', import.meta.url),'utf8');
const section=(a,b)=>html.slice(html.indexOf(a),html.indexOf(b,html.indexOf(a)));
const source=[
  section('var transport=null,gimbalModeBusy=', '\n'),
  section('if(!state.connected){if(gimbalPreviewPath)stopLiveGimbalStream();','$("#primaryNav").hidden').replace(/^([\s\S]*)$/,'function connectionRender(){$1}'),
  section('function syncVideoSource()',  'function gimbalWebrtcUrl('),
  section('function closeGimbalReader(', 'function updateVideoSpecs('),
  section('function stopLiveGimbalStream(', 'function refreshGimbalVideoStream('),
  section('$("#liveGimbalWebrtc").addEventListener("loadedmetadata"', '$("#refreshGimbalVideo").addEventListener(')
].join('\n');

function harness(rvfc=true) {
  let clock=0, seq=0, opened=0, running=0, peak=0, mj=false, closed=0;
  const timers=new Map(), opts=[], frames=new Map();
  function advance(ms) {
    const end=clock+ms;
    for (;;) {
      const next=[...timers].filter(([,t])=>t.at<=end).sort((a,b)=>a[1].at-b[1].at)[0];
      if (!next) break;
      timers.delete(next[0]);clock=next[1].at;next[1].cb();
    }
    clock=end;
  }
  function el(){return {hidden:false,pause(){},play(){return Promise.resolve()},removeAttribute(){},
    addEventListener(n,f){this[n]=f;}};}
  const video=el(),image=el(),demo=el();
  video.readyState=2;video.currentTime=0;video.webkitDecodedFrameCount=0;
  image.naturalWidth=960;
  if(rvfc){
    video.requestVideoFrameCallback=cb=>{frames.set(++seq,cb);return seq;};
    video.cancelVideoFrameCallback=id=>frames.delete(id);
  }
  const e={
    document:el(),window:el(),state:{connected:true,view:'device',transportMode:'live'},
    $:s=>s==='#liveGimbalFeed'?image:s==='#liveGimbalWebrtc'?video:demo,
    location:{hostname:'device'},updateVideoSpecs(){},drawGimbalOverlay(){},requestAnimationFrame(){},
    setGimbalVideoState(s,t){e.gimbalVideoStatus=s;e.gimbalVideoTransport=t;},
    addLog(){},gimbalWebrtcUrl(){return '/whep'},
    setTimeout(cb,ms){timers.set(++seq,{at:clock+ms,cb});return seq;},clearTimeout(id){timers.delete(id);},
    MediaMTXWebRTCReader:class {
      constructor(o){opts.push(o);opened++;running++;peak=Math.max(peak,running);}
      close(){assert(!this.closed);this.closed=true;running--;closed++}
    },
    createGimbalMjpegPreview(){return {isActive:()=>mj,start(){assert(!mj);mj=true},stop(){mj=false}};}
  };
  vm.runInNewContext(source,e);
  function track(){opts.at(-1).onTrack({streams:[{}]});}
  function present(time,age=10){
    if(rvfc){
      const [id,cb]=[...frames][0];frames.delete(id);
      cb(clock,{mediaTime:time,receiveTime:clock-age,presentationTime:clock-1});
    }else{
      video.currentTime=time;video.webkitDecodedFrameCount++;video.timeupdate();
    }
  }
  function jpg(ms){for(let t=0;t<ms;t+=100){image.load?.();advance(Math.min(100,ms-t));}}
  function stats(){return {opened,closed,running,peak,mj,timers:timers.size,frames:frames.size};}
  function clean(){
    e.stopLiveGimbalStream();advance(60000);
    assert.equal(running,0);assert.equal(opened,closed);assert.equal(mj,false);
    assert.equal(timers.size+frames.size,0);assert.equal(video.srcObject,null);
  }
  e.syncVideoSource();advance(3200);assert(mj);image.load();
  return {e,advance,stats,opts,video,image,track,present,jpg,clean,frames};
}

test('healthy fallback retries a stalled primary while preserving fallback until fresh frames',()=>{
  const h=harness();
  h.jpg(3100);assert.equal(h.stats().opened,1);
  h.jpg(100);assert.equal(h.stats().opened,2);
  h.track();assert.equal(h.e.gimbalVideoTransport,'MJPEG');
  h.present(1,600);h.present(2);h.present(2);assert(h.stats().mj);
  h.jpg(600);h.present(3);assert(h.stats().mj);
  h.jpg(100);h.present(4);assert.equal(h.e.gimbalVideoTransport,'WEBRTC');assert(!h.stats().mj);
  assert.equal(h.stats().peak,1);
  h.image.load();h.image.error();
  assert.equal(h.e.gimbalPreviewPath,'webrtc');h.clean();
});
test('background failure leaves MJPEG live, no overlapping probes and delay grows to a cap',()=>{
  const h=harness();
  for(const ms of [3200,6400,12800,25600,25600]){
    h.jpg(ms-100);assert.equal(h.stats().running,0);
    h.jpg(100);assert.equal(h.stats().running,1);
    h.opts.at(-1).onError('fixture failure');
    assert.equal(h.stats().running,0);assert(h.stats().mj);assert.equal(h.e.gimbalVideoTransport,'MJPEG');
  }
  assert.equal(h.stats().peak,1);h.clean();
});
test('a stalled probe expires without touching the active fallback',()=>{
  const h=harness();h.jpg(3200);h.track();h.jpg(7900);assert.equal(h.stats().running,1);
  h.jpg(100);assert.equal(h.stats().running,0);assert(h.stats().mj);h.clean();
});
test('visibility, pagehide, disconnect and leaving device close both paths and ignore stale callbacks',()=>{
  for(const action of ['visibility','pagehide','disconnect','leave']){
    const h=harness();h.jpg(3200);h.track();
    const callback=[...h.frames.values()][0];
    if(action==='visibility'){h.e.document.hidden=true;h.e.document.visibilitychange();}
    if(action==='pagehide')h.e.window.pagehide();
    if(action==='disconnect'){h.e.state.connected=false;h.e.connectionRender();}
    if(action==='leave'){h.e.state.view='map';h.e.syncVideoSource();}
    h.track();h.opts.at(-1).onError('late');callback(5,{mediaTime:1});h.advance(60000);
    assert.deepEqual(h.stats(),{opened:2,closed:2,running:0,peak:1,mj:false,timers:0,frames:0});
  }
});
test('MJPEG error while probing releases both streams and admits one retry',()=>{
  const h=harness();h.jpg(3200);h.track();h.image.error();h.e.retryGimbalMjpeg();
  assert.equal(h.stats().running,0);assert(!h.stats().mj);
  h.advance(900);assert.equal(h.stats().running,1);assert.equal(h.stats().peak,1);
  h.clean();
});
test('older browsers require advancing playback time as well as decoded frames',()=>{
  const h=harness(false);h.jpg(3200);h.track();h.present(2);h.present(2);assert(h.stats().mj);
  h.present(3);assert(!h.stats().mj);h.clean();
});
test('a flapping WebRTC session does not reset backoff; stable playback eventually does',()=>{
  const h=harness();h.jpg(3200);h.track();h.present(1);h.present(2);
  h.opts.at(-1).onError('flap');h.jpg(3200);assert.equal(h.stats().running,0);
  h.jpg(3200);h.track();h.present(1);h.present(2);
  for(let i=0;i<16;i++){h.advance(1000);h.present(i+3);}
  h.opts.at(-1).onError('failure');h.jpg(3200);assert.equal(h.stats().running,1);h.clean();
});


function toggleFixture(){
  const h=harness(),e=h.e;
  const orig=e.$,nodes=new Map();
  e.localize=s=>s;
  e.$=s=>{
    if(['#liveGimbalWebrtc','#liveGimbalFeed','#gimbalVideo'].includes(s))return orig(s);
    if(!nodes.has(s))nodes.set(s,{classList:{toggle(){}},setAttribute(k,v){this[k]=v;},hidden:true,dataset:{}});
    return nodes.get(s);
  };
  const sectionFn=name=>section('function '+name+'(','\n}').concat('\n}');
  vm.runInNewContext(['renderPreviewChoice','toggleGimbalPreview','currentGimbalImageSource',
    'handleGimbalVideoClick','isGimbalVideoInterrupted','refreshGimbalVideoStream'].map(sectionFn).join('\n'),e);
  e.state.emergency=true;e.state.recording=true;e.state.controlLink=true;e.state.gimbalMode='click';
  e.gimbalControlAvailable=()=>true;
  e.gimbalVideoMapping=()=>{throw Error('blank target mapped')};
  e.ensureTransport=()=>{throw Error('unexpected control request')};
  e.gimbalVideoTransport='MJPEG';
  h.event={preventDefault(){},stopPropagation(){},target:{closest(){return null;}}};
  h.toggle=()=>e.toggleGimbalPreview(h.event);
  return h;
}

test('preview off closes both readers during probe, keeps controls and recording, blocks blank clicks',()=>{
  const h=toggleFixture(),{e}=h;h.jpg(3200);h.track();h.toggle();
  assert(e.state.previewOff);assert.equal(e.gimbalVideoStatus,'previewOff');
  assert.equal(e.$('#toggleGimbalPreview').textContent,'开预览');assert(e.$('#refreshGimbalVideo').disabled);
  assert(!e.$('#previewOffMessage').hidden);assert.equal(e.currentGimbalImageSource(),null);
  e.handleGimbalVideoClick(h.event);e.refreshGimbalVideoStream();e.startMjpegFallback('stale');
  e.document.hidden=true;e.document.visibilitychange();e.document.hidden=false;e.document.visibilitychange();
  h.opts.at(-1).onError('late');h.advance(90000);
  assert.equal(h.stats().running,0);assert.equal(h.stats().timers,0);assert.equal(h.stats().mj,false);
  assert.equal(h.stats().opened,2);assert(e.state.emergency&&e.state.recording&&e.state.controlLink);
  h.toggle();assert.equal(h.stats().running,1);assert.equal(e.state.previewOff,false);
  e.handleGimbalVideoClick(h.event);h.track();e.handleGimbalVideoClick(h.event);
  h.present(2);assert.equal(e.gimbalVideoTransport,'WEBRTC');h.clean();
});

test('view changes cannot restart a disabled preview, while session teardown resets the choice',()=>{
  const h=toggleFixture(),{e}=h;h.toggle();e.state.view='map';e.syncVideoSource();e.state.view='device';e.syncVideoSource();
  h.advance(12000);assert.equal(h.stats().opened,1);
  e.state.connected=false;
  vm.runInNewContext(section('if(!state.connected)state.previewOff=false;', 'state.recordingChannels?.render();'),e);
  assert.equal(e.state.previewOff,false);
  e.state.connected=true;e.syncVideoSource();assert.equal(h.stats().running,1);
  h.clean();
});
