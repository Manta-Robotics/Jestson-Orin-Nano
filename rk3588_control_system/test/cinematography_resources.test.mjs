import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import os from 'node:os';
import { CinematographySession } from '../backend/cinematography_session.js';
import { openCinemaPolicy } from '../backend/cinematography_worker.js';

test('each response uses one registry snapshot and the next request refreshes it', () => {
  let n=0;
  const s = new CinematographySession({blocker:()=>null, defaultVisionEnabled:true,
    visionTargets:()=>({swimmer:{available:false,reason:'missing-'+ ++n}})});
  for (const i of [1,2]) {
    const r=s.state();
    assert.equal(n,i);
    assert.equal(r.vision_targets.swimmer.reason,'missing-'+i);
    assert.equal(r.reason,r.vision_targets.swimmer.reason);
  }
  assert.throws(()=>s.start(),/missing-3/);
  assert.equal(n,3);
});

test('the on-demand worker owns the thread setting and honours overrides', async t=>{
  const dir=fs.mkdtempSync(path.join(os.tmpdir(),'manta-actor-env-'));
  const stub=path.join(dir,'stub');
  const prev={...process.env};
  t.after(()=>{
    fs.rmSync(dir,{recursive:true,force:true});
    for(const key of ['OPENBLAS_NUM_THREADS','MANTA_PPO_PYTHON'])
      if (prev[key]===undefined) delete process.env[key]; else process.env[key]=prev[key];
  });
  fs.writeFileSync(stub,'#!/bin/sh\nprintf \'{"type":"ready","policyVersion":"%s"}\\n\' "$OPENBLAS_NUM_THREADS"\ncat >/dev/null\n',{mode:0o700});
  process.env.MANTA_PPO_PYTHON=stub;
  for (const value of [undefined,'3']) {
    if (value) process.env.OPENBLAS_NUM_THREADS=value;
    else delete process.env.OPENBLAS_NUM_THREADS;
    const response=Promise.withResolvers();
    const worker=openCinemaPolicy(dir,{ready:response.resolve,error:response.reject});
    try { assert.equal(await response.promise,value ?? '1'); }
    finally {worker.close(); await worker.closed;}
    assert.equal(process.env.OPENBLAS_NUM_THREADS,value);
  }
});
