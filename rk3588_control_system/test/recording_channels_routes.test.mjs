// Exercise server-side handlers and recorder notifications without importing
// the service entry point, opening device files, binding ports or sending packets.
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import vm from 'node:vm';
import {RecordingGroup,RecordingControls,stereoSources} from '../backend/dual_recording.js';
const source=fs.readFileSync(new URL('../backend/server.js',import.meta.url),'utf8');
const section=(from,to)=>{
  const i=source.indexOf(from),j=source.indexOf(to,i+1);
  assert.ok(i>=0 && j>i,from);
  return source.slice(i,j);
};
function handlerFixture(){
  const routes={},calls=[],events=[],frames=[],broadcasts=[];
  const box={app:{post:(k,f)=>routes[k]=f},io:{emit:(k,s)=>broadcasts.push(s)},
    experimentLive:{recordState:s=>frames.push(s),event:(...a)=>events.push(a)},
    GIMBAL_RECORD_INPUT:'local',RECORDINGS_DIR:'test',recordingDirectories:{},FFMPEG_BIN:'none',recordingConfig:{},
    recordingControlBusy:false,stereoSources,cameraRecorder:null,
    listGimbalRecordings(){calls.push('listing');return [];},publicBaseUrl(){return ''}};
  function channel(key){
    return {instanceId:key,phase:'idle',state(){
      return {instanceId:key,phase:this.phase,active:this.phase==='recording',desired:this.phase==='recording',
        recording_id:this.session?.id||null,clip_id:'clip-'+key,current:this.session?{segmentCount:1,elapsedMs:55}:null};
    },start(o){calls.push('start-'+key);this.phase='recording';this.session={...o,id:key};
      box.notify(this.state());return {state:this.state()};},
      async stop(){calls.push('stop-'+key);this.phase='stopped';box.notify(this.state());}};
  }
  const a8Recorder=channel('gimbal');
  const stereoRecorders=Object.fromEntries(stereoSources.map(k=>[k,channel(k)]));
  const gimbalRecorder=new RecordingGroup(a8Recorder,stereoRecorders);
  const recordingControls=new RecordingControls(gimbalRecorder,{timestamp:()=>42,
    beforeA8:()=>{calls.push('a8');return {};},afterA8:()=>calls.push('tf-start'),
    tfActive:()=>false,stopA8:()=>calls.push('camera-stop'),finishA8:()=>calls.push('tf-stop')});
  Object.assign(box,{a8Recorder,stereoRecorders,gimbalRecorder,recordingControls});
  const c=vm.createContext(box);
  vm.runInContext(section('const recordingTransitions =','const a8Recorder =')+
    '\nthis.notify=recordingOptions.onChange;\n'+section('function recordingPhase(','async function selectRecordingInput(')+
    section('function recordingSource(', "app.get('/api/gimbal/recordings',"),c);
  async function invoke(action,body){
    const result={statusCode:200,status(v){this.statusCode=v;return this;},json(payload){this.payload=payload;return this;}};
    await routes['/api/gimbal/recording/'+action]({body},result);
    return [result.statusCode,result.payload];
  }
  return {invoke,box,calls,frames,events,broadcasts};
}
test('stereo-only session never enables A8 telemetry, and never invents aligned clip IDs',async()=>{
  const {invoke,calls,frames,events,broadcasts,box}=handlerFixture();
  const [code,a]=await invoke('start',{source:'stereo_main'});
  assert.equal(code,200);assert.equal(a.state.channels.stereo_main.active,true);
  assert.equal(a.state.channels.gimbal.active,false);assert.equal(a.state.clip_id,null);
  box.notify(box.stereoRecorders.stereo_main.state());
  const [,b]=await invoke('stop',{source:'stereo_main'});
  assert.equal(b.state.channels.stereo_main.phase,'ready');assert.equal(b.state.source,'stereo_main');
  assert.equal(b.state.active,false);assert.equal(b.state.recording_id,'stereo_main');
  assert.equal('recordings' in b,false);assert.equal(frames.length,0);assert.equal(events.length,2);
  assert.ok(events.every(e=>e[3].source==='stereo_main' && !e[2].clip_id));
  assert.deepEqual(calls,['start-stereo_main','stop-stereo_main']);
  assert.deepEqual(broadcasts.map(s=>s.revision),[1,2,3]);
});
test('A8 and 03 report independent controls, stop results and events',async()=>{
  const {invoke,calls,frames,events}=handlerFixture();
  await invoke('start',{source:'gimbal'});await invoke('start',{source:'stereo_right'});
  const [code,r]=await invoke('stop',{source:'gimbal'});
  assert.equal(code,200);assert.equal(r.active,false);assert.equal(r.state.active,true);
  assert.equal(r.state.source,'stereo_right');assert.equal(r.state.clip_id,null);
  assert.equal(r.state.channels.gimbal.phase,'ready');
  assert.deepEqual(frames.map(s=>s.phase),['recording','ready']);
  assert.equal(events.length,1);assert.equal(events[0][3].source,'stereo_right');
  assert.equal(calls.includes('listing'),false);assert.equal(calls.includes('tf-stop'),true);
});
test('legacy start is A8 only, stop all still supplies the catalogue',async()=>{
  const {invoke,calls}=handlerFixture();
  const [,a]=await invoke('start',{});assert.equal(a.source,'gimbal');
  assert.deepEqual(calls,['a8','start-gimbal','tf-start']);
  await invoke('start',{source:'stereo'});
  const [,b]=await invoke('stop');assert.equal(b.source,'all');assert.equal(b.active,false);
  assert.deepEqual(b.recordings,[]);assert.equal(calls.at(-1),'listing');
});
test('unknown channel never falls through to legacy all-stop, including during encoding changes',async()=>{
  const {invoke,calls,box}=handlerFixture();
  for(const key of ['start','stop']) for(const body of [[],1,{source:null},{source:'__proto__'},{source:'bad'}])
    assert.equal((await invoke(key,body))[0],400);
  assert.deepEqual(calls,[]);box.recordingControlBusy=true;
  assert.equal((await invoke('start',{source:'gimbal'}))[0],409);
  assert.equal((await invoke('start',{source:'stereo'}))[0],200);
  box.stereoRecorders.stereo_right.phase='stopping';
  assert.equal((await invoke('start',{source:'stereo_right'}))[0],409);
});
