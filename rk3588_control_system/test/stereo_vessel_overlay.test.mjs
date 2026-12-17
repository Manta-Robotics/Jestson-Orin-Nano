import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {runInNewContext} from 'node:vm';

const src = readFileSync(new URL('../frontend/js/stereo-depth-readout.js', import.meta.url), 'utf8');
const label = {textContent:''};
const mark = {dataset:{},setAttribute(k,v){this[k]=v},style:{setProperty(k,v){this[k]=v}}};
const ctx = {save(){},translate(){},rotate(){},drawImage(){},restore(){},clearRect(){}};
const frame = {width:1024,height:576};
const hit = {ts:10,state:'worker',target:'vessel',score:.867,box:[160,90,480,270]};
function sample(){
  const js={clearTimeout,setTimeout,targetNames:{vessel:'船体',swimmer:'泳者',swim_cap:'泳帽',face:'人脸'},performance:{now:()=>1000},setText:(e,t)=>{e.textContent=t}};
  runInNewContext(src.slice(src.indexOf('function targetMarker('),src.indexOf('const preview = document.querySelector('))+
    src.slice(src.indexOf('function hide(v,'),src.indexOf('setInterval(()=>{',src.indexOf('function hide(v,'))),js);
  const view={index:0,events:[],label,mark,canvas:{getContext:()=>ctx},status:{},live:{dataset:{}},detection:{}};
  return {js,view,show:(meta,age=200)=>js.paint(view,frame,meta,2,age)};
}
test('worker and idle camera use the same upright half-image coordinates',()=>{
  const {show,view}=sample();
  for(const state of ['worker','one_eye','both_boxes','detected']){
    show({...hit,state});
    assert.equal(view.mark.hidden,false);
    assert.equal(label.textContent,'船体 87%');
    assert.equal(mark.style['--box-left'],'12.5%');
    assert.equal(mark.style['--box-top'],'12.5%');
    assert.equal(mark.style['--box-height'],'25%');
    assert.equal(mark.style['--box-width'],'25%');
  }
});
test('the late box belongs only to that frame and cannot extend its lifetime',()=>{
  const {show,view}=sample();
  show({ts:10,state:'pending'});
  const deadline=view.validUntil;
  assert.ok(mark.hidden);
  show(hit,100);
  assert.ok(!mark.hidden);
  assert.equal(view.validUntil,deadline);
  assert.equal(view.events.length,1);
  show({ts:11,state:'no_target'});
  assert.ok(mark.hidden);
  show(hit);
  assert.ok(mark.hidden);
});
test('other targets and invalid or missing scores cannot produce vessel labels',()=>{
  const {show}=sample();
  for(const fields of [{target:'face'},{target:'swimmer'},{target:'swim_cap'},{target:null},
    {state:'no_target'},{state:'expired'},{score:undefined},{score:1.3},{box:[0,1,0,7]},
    {box:[-1,1,2,4]},{box:[1,1,1281,721]},{box:[0,1,NaN,7]}]){
    show({...hit,...fields});
    assert.ok(mark.hidden);
  }
});
test('delay is marked separately from detection and expired frames clear the overlay',()=>{
  const {show,view}=sample();
  show(hit,520);
  assert.equal(label.textContent,'船体 · 延迟');
  assert.equal(mark.dataset.late,'true');
  assert.match(mark['aria-label'],/延迟.*87%/);
  show(hit,1250);
  assert.ok(mark.hidden);
  assert.equal(view.hasFrame,false);
  assert.equal(view.detection.textContent,'');
});
for(const [target,name] of Object.entries({vessel:'船体',swimmer:'泳者',swim_cap:'泳帽',face:'人脸'})){
  test(target+' separates measurements, weak detections, predictions and loss',()=>{
    const {show,view}=sample();
    const measured={...hit,target,tracking_state:'observed',tracking_score:.90,missed_frames:0,prediction_age_ms:0};
    show(measured);
    assert.equal(label.textContent,name+' 87%');
    show({...measured,ts:110,tracking_state:'weak',score:.38,tracking_score:.55});
    assert.equal(mark.dataset.mode,'weak');
    assert.match(label.textContent,/低可信/);
    assert.match(view.detection.textContent,/38%/);
    show({...measured,ts:210,tracking_state:'predicted',score:undefined,tracking_score:.39,missed_frames:1,prediction_age_ms:100});
    assert.equal(mark.dataset.mode,'predicted');
    assert.equal(label.textContent,name+' · 预测');
    assert.doesNotMatch(mark['aria-label'],/置信度|%/);
    assert.match(view.detection.textContent,/预测 1\/5 · 跟踪分 39/);
    show({ts:310,state:'worker',target,tracking_state:'lost'});
    assert.equal(mark.hidden,true);
    assert.equal(view.detection.textContent,'未检测到'+name);
  });
}
test('expired or malformed forecasts never draw, including a measured score on a prediction',()=>{
  const {show}=sample();
  const predicted={...hit,state:'no_target',tracking_state:'predicted',score:null,
    tracking_score:.42,missed_frames:3,prediction_age_ms:240};
  show(predicted,80);
  assert.equal(mark.hidden,false);
  for (const invalid of [{score:.94},{missed_frames:0},{missed_frames:6},
    {prediction_age_ms:501},{tracking_score:-.1},{tracking_score:NaN},{state:'expired'}]){
    show({...predicted,...invalid},80);
    assert.ok(mark.hidden);
  }
  show(predicted,580);
  assert.ok(mark.hidden);
});
test('loss deadline survives repeated JPEG updates and an interrupted stream',()=>{
  const {js,show,view}=sample();
  let now=1000, expire;
  js.performance.now=()=>now;
  js.setTimeout=(callback,delay)=>{expire=callback;return delay};
  js.clearTimeout=()=>{};
  const pred={...hit,ts:400,tracking_state:'predicted',score:null,tracking_score:.22,
    missed_frames:4,prediction_age_ms:400};
  show(pred,70);
  assert.equal(view.predictionUntil,1100);
  assert.equal(view.predictionTimer,100);
  now=1070;
  show(pred,140);
  assert.equal(view.predictionTimer,30);
  now=1100;
  expire();
  assert.equal(mark.hidden,true);
  show(pred,170);
  assert.equal(mark.hidden,true);
  show({...hit,ts:520},80);
  assert.equal(mark.hidden,false);
  assert.equal(mark.dataset.mode,'observed');
});

const snapshot=marker=>({
  w:marker.width*1280,h:marker.height*720,
  x:(marker.left+marker.width/2)*1280,y:(marker.top+marker.height/2)*720
});
const distance=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y);
const boat=(ts,x,y,w,h,extra={})=>({...hit,ts,task_generation:1,box:[x-w/2,y-h/2,x+w/2,y+h/2],...extra});
test('vessel scale and center are bounded in final eye pixels, including diagonal and prediction',()=>{
  const {view,show}=sample();
  show(boat(10,500,350,200,120));
  let prev=snapshot(view.marker);
  for(const [i,fields] of [{},{tracking_state:'weak'},{tracking_state:'predicted',prediction_age_ms:90,
      missed_frames:1,score:null,tracking_score:.43}].entries()){
    const frame=boat(110+100*i,prev.x+36,prev.y+36,prev.w*1.27,prev.h*.78,fields);
    const original=frame.box.slice();
    show(frame,50);
    const current=snapshot(view.marker);
    assert.ok(current.w>prev.w && current.w<=prev.w*1.10+1e-6);
    assert.ok(current.h<prev.h && current.h>=prev.h*.90-1e-6);
    assert.ok(distance(prev,current)<=32+1e-6);
    assert.deepEqual(frame.box,original);
    show(frame,56);
    assert.deepEqual(snapshot(view.marker),current);
    prev=current;
  }
  show({ts:410,state:'no_target'});
});
test('small and large vessels have separate radial limits including after a skipped frame',()=>{
  for(const [w,h,shift,limit] of [[32,24,22,10],[240,150,60,32]]){
    const {view,show}=sample();
    show(boat(100,400,210,w,h));
    const a=snapshot(view.marker);
    show({ts:200,state:'pending',task_generation:1});
    show(boat(350,400+shift,210,w,h));
    assert.ok(Math.abs(distance(a,snapshot(view.marker))-limit)<1e-6);
  }
});
test('outliers cannot pull the marker away, unrelated targets and task changes start clean',()=>{
  const {view,show}=sample();
  show(boat(100,250,180,80,48));
  show(boat(200,870,440,150,90));
  assert.ok(view.mark.hidden);
  assert.match(view.detection.textContent,/确认船体/);
  show(boat(300,256,180,80,48));
  assert.equal(snapshot(view.marker).x,256);
  show(boat(400,870,440,150,90,{task_generation:2}));
  assert.equal(snapshot(view.marker).x,870);
  show(boat(500,190,250,52,36,{target:'swim_cap',tracking_state:'observed'}));
  assert.ok(Math.abs(snapshot(view.marker).x-190)<1e-6);
  show(boat(600,760,300,104,60));
  assert.equal(snapshot(view.marker).x,760);
  show(boat(1101,320,260,90,44));
  assert.equal(snapshot(view.marker).x,320);
});
test('vessel tag stays on one side when the upper edge flickers around the label threshold',()=>{
  const {view,show}=sample();
  show(boat(1,320,245,98,66));
  assert.equal(view.mark.dataset.below,'true');
  show(boat(101,322,256,98,66));
  assert.equal(view.mark.dataset.below,'true');
});
