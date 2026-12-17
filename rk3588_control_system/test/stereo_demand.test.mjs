import assert from 'node:assert/strict';
import test from 'node:test';
import { PerceptionService } from '../backend/perception_service.js';
import { PerceptionTaskService } from '../backend/perception_task_service.js';
import { installStereoPreview, coordinates } from '../backend/stereo_preview.js';

const id='a'.repeat(32);
function setup() {
  const tasks = new PerceptionTaskService({perception:new PerceptionService()});
  const app = {get(url, fn) { if(url.endsWith('/points')) this.read=fn; }, post(url, fn) { this.write=fn; }};
  installStereoPreview(app, {tasks, filename:'unused-stereo-test.json'});
  const response = () => ({ code:200, set(){return this;}, status(n){this.code=n;return this;}, json(data){return {code:this.code,...data};} });
  const send = (action,token=id)=>app.write({body:{action,id:token}},response());
  return {tasks,send,read:()=>app.read({},response(),err=>{throw err;})};
}

test('polling and idle UWB never wake cameras, manual points do not produce control input', async () => {
  const {tasks,send,read}=setup();
  const base=tasks.getTask();
  for(let i=0;i<5;i++) assert.equal((await read()).mode,'off');
  assert.equal(send('start','bad').code,400);
  assert.equal(send('renew').code,409);
  assert.equal(send('start').mode,'manual');
  assert.equal(send('renew').mode,'manual');
  assert.equal((await read()).enabled,true);
  assert.equal(tasks.getTask().target_type,null);
  assert.equal(tasks.getTask().generation,base.generation);
  assert.deepEqual(tasks.getTask().owners,[]);
  assert.equal(tasks.state().position_ready,false);
  assert.equal(tasks.guardObservation({source:'stereo'}).ok,false);
  assert.equal(send('stop').mode,'off');
  assert.deepEqual(tasks.getTask(),base);
});

test('a stale timer, release, disconnect or renewal cannot overwrite newer demand', async t => {
  let now=1000;
  t.mock.method(performance,'now',()=>now);
  const {send,read,tasks}=setup();
  send('start');
  now+=4000;
  send('renew');
  now+=4999;
  assert.equal((await read()).mode,'manual');
  now++;
  assert.equal((await read()).mode,'off');
  assert.equal(send('renew').code,409);
  send('start','b'.repeat(32));
  assert.equal(send('stop').mode,'manual');
  tasks.clearManualPoints();
  assert.equal((await read()).mode,'off');
});

test('automatic vision wins, co-owners persist and stale leases cannot restart a stopped task', async () => {
  for(const target of ['swimmer','vessel','face','swim_cap']){
    const {tasks,send,read}=setup();
    send('start');
    tasks.request('follow',target);
    tasks.request('cinema',target);
    const before=tasks.getTask();
    assert.equal(send('renew').code,409);
    assert.equal(send('start').code,409);
    assert.equal(send('stop').mode,'auto');
    assert.deepEqual(tasks.getTask(),before);
    assert.equal((await read()).enabled,target==='vessel');
    tasks.release('follow');
    assert.equal((await read()).mode,'auto');
    tasks.release('cinema');
    assert.equal((await read()).mode,'off');
    assert.equal(send('renew').code,409);
  }
});

test('frames predating activation and expired or out-of-range points are blank',()=>{
  const p={x:0,y:1.2};
  const rows=[{ts:1000,xy:p},{ts:1010,xy:p},{ts:1011,xy:{x:6,y:0}}];
  assert.deepEqual(coordinates(rows,1050,1005).points,[null,p,null]);
  assert.deepEqual(coordinates(rows,2011).points,[null,null,null]);
});
