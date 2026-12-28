import assert from 'node:assert/strict';
import test from 'node:test';
import { CinematographySession } from '../backend/cinematography_session.js';
import { installCinematographyApi } from '../backend/cinematography_api.js';

function fixture(t, visual=false) {
  const calls = [];
  const board = {
    defaultVisionEnabled:visual, trailAvailable:true, blocker:()=>null,
    visionTargets:()=>({swimmer:{available:true}}),
    camera: p=>calls.push(['camera',p]), releaseCamera(){}, reset(){}, neutral: r=>calls.push(['neutral',r]),
    openPolicy(){ calls.push(['policy']);return {close(){}}; },
    event: (kind, data)=>calls.push([kind,data?.mode])
  };
  const s = new CinematographySession(board);
  t.after(()=>{if (s.active) s.stop();});
  const routes = new Map();
  installCinematographyApi({get:(k,fn)=>routes.set(k,fn),post:(k,fn)=>routes.set(k,fn)},s);
  const invoke=async (name,body={})=>{
    const response={statusCode:200,status(code){this.statusCode=code;return this;},json(o){this.body=o;}};
    await routes.get('/api/cinematography/'+name)({body},response);
    return response;
  };
  return {s,calls,invoke};
}
for (const visual of [false,true]) {
  test('only PPO is advertised and retired requests have no side effects, vision='+visual,async t=>{
    const {s,calls,invoke}=fixture(t,visual);
    assert.deepEqual((await invoke('state')).body.data.modes,['ppo']);
    for (const mode of ['uwb_trail','follow','orbit',false,'',{}]) {
      const r=await invoke('start',{mode});
      assert.equal(r.statusCode,400);
      assert.equal(r.body.code,'INVALID_ARGUMENT');
      assert.throws(()=>s.start({mode}),/PPO/);
    }
    assert.equal(s.active,false);
    assert.deepEqual(calls,[]);
  });
  for (const body of [{},{mode:'ppo'}]) {
    test('PPO acquires the correct tracking source, vision='+visual+', request='+JSON.stringify(body),async t=>{
      const {calls,invoke}=fixture(t,visual);
      const r=await invoke('start',body);
      assert.equal(r.statusCode,200,JSON.stringify(r.body));
      assert.equal(r.body.data.mode,'ppo');
      assert.equal(r.body.data.p_enabled,visual);
      assert.deepEqual(calls.filter(c=>['camera','policy','start'].includes(c[0])),[['policy'],['camera',visual],['start','ppo']]);
      assert.equal((await invoke('stop')).body.data.mode,null);
    });
  }
}
