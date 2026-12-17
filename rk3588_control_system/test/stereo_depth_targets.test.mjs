import { readFileSync } from 'node:fs';
import { test } from 'node:test';
import assert from 'node:assert/strict';
import {runInNewContext} from 'node:vm';

const source = readFileSync(new URL('../frontend/js/stereo-depth-readout.js', import.meta.url), 'utf8');
function fixture() {
  const context = {document: {querySelector:()=>null,querySelectorAll:()=>[]},
    window: {dispatchEvent(){}}, Event, performance, setTimeout:()=>0, clearTimeout(){}};
  runInNewContext(source.split("const preview = document.querySelector(")[0], context);
  const node = () => ({textContent:'', style:{}});
  const view = {host:{dataset:{stereoDepth:'console'}}, distance:node(), bearing:node(), rate:node(),
    status:node(), reference:node()};
  const show = (kind, overrides = {}, state='ready') => context.showDepth(view, {
    max_age_ms:500,task:{target_type:kind,request_id:'r',generation:2, state,
      loaded:{state,stream_epoch:'active',sensor_id:'front'}},
    depth_probe:{frame:'camera_optical_rdf',distance_m:99,bearing_deg:40,age_ms:2},
    observations:[{source:'stereo',target_type:kind,task_request_id:'r',task_generation:2,stream_epoch:'active',
      sensor_id:'front',captured_at_ms:1000,age_ms:20,sequence:1,status:'detected',track_id:'a',depth_valid:true,
      position:{valid:true,frame:'body_frd',forward_m:3,right_m:4},...overrides}]},10);
  return {view, show, position:context.window.MantaStereoPosition};
}

for (const [kind, name] of Object.entries({vessel:'船体',swimmer:'泳者',swim_cap:'泳帽',face:'人脸'})) {
  test(kind + ' uses measured body position, never a mismatched target or the centre probe', () => {
    const {view,show,position} = fixture();
    show(kind, {task_generation:1});
    assert.equal(view.distance.textContent,'— m');
    show(kind);
    assert.ok(view.reference.textContent.includes(name));
    assert.equal(view.distance.textContent,'5.00 m');
    assert.equal(Boolean(position.read()?.result),kind === 'vessel');
    show(kind,{sequence:2,status:'no_target',selection_reason:'ambiguous'});
    assert.equal(view.distance.textContent,'— m');
    assert.equal(position.read()?.result ?? null,null);
  });
}
test('switch, stale epoch, track change and load failures clear prior measurements', () => {
  const {view,show,position} = fixture();
  show('vessel');
  show('swim_cap',{stream_epoch:'old'});
  assert.equal(view.distance.textContent,'— m');
  assert.equal(position.read(),null);
  show('swim_cap');
  show('swim_cap',{track_id:'b',sequence:2,captured_at_ms:1100,
      position:{valid:true,frame:'body_frd',forward_m:10,right_m:0}});
  assert.equal(view.distance.textContent,'10.00 m');
  assert.equal(view.vesselHistory.length,1);
  show('swim_cap',{sequence:3,age_ms:600});
  assert.equal(view.distance.textContent,'— m');
  show('face',{},'loading');
  assert.match(view.status.textContent,/正在加载人脸/);
  show('face',{},'error');
  assert.match(view.status.textContent,/人脸模型不可用/);
  show(null);
  assert.equal(view.distance.textContent,'99.00 m');
});