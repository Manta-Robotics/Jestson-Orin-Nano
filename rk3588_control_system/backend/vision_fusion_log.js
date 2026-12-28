// Diagnostics only. No hardware I/O, API calls, or controller state changes.
import { promises as fs } from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { randomUUID } from 'node:crypto';

const folder = path.join(os.homedir(), 'manta_vision_logs');
const current = path.join(os.homedir(), 'manta_logs', 'current.json');
const writer = randomUUID().slice(0, 12);
const limit = 2 * 1024**3, reserve = 5 * 1024**3;
const queue = [];
let busy = false, total = null, part = 0, bytes = 0, file, scanned = 0, reported = 0;
let written = 0, dropped = 0, errors = 0, lastError = null, seq = 0, warned = 0;

function error(err) {
    errors++;
    lastError = String(err?.message || err).slice(0,160);
    if (Date.now()-warned>60000) {
        console.warn('[vision-log] fusion:',lastError);
        warned = Date.now();
    }
}

async function append(batch, now) {
    if (total===null || now-scanned>60000) {
        const files = (await fs.readdir(folder)).filter(n=>n.startsWith('fusion-') && n.endsWith('.jsonl'));
        let sum = 0;
        for (const name of files) sum += (await fs.stat(path.join(folder,name))).size;
        total=sum; scanned=now;
    }
    const disk = await fs.statfs(folder);
    if (disk.bavail*disk.bsize < reserve) throw Error('low disk space');
    let session_id=null;
    try { session_id=JSON.parse(await fs.readFile(current,'utf8')).session_id ?? null; } catch {}
    const data = batch.map(s=>JSON.stringify({...s,session_id})).join('\n')+'\n';
    const length = Buffer.byteLength(data);
    if (total+length>limit) throw Error('fusion quota reached');
    if (!file || bytes+length>32*1024**2) {
        file=path.join(folder,'fusion-'+now+'-'+writer+'-'+(++part)+'.jsonl');
        bytes=0;
    }
    await fs.appendFile(file,data,{mode:0o600});
    bytes+=length; total+=length; written+=batch.length;
    lastError=null;
}

export async function flush() {
    const now=Date.now();
    if (busy || (!queue.length && now-reported<5000 && now>=reported)) return;
    busy=true;
    const batch=queue.splice(0,256);
    try {
        await fs.mkdir(folder,{recursive:true,mode:0o700});
        if (batch.length) {
            try { await append(batch,now); }
            catch (e) { dropped+=batch.length; error(e); }
        }
        if (now-reported>=5000 || now<reported) {
            reported=now;
            const dest=path.join(folder,'fusion.status.json');
            const tmp=dest+'.'+writer+'.tmp';
            await fs.writeFile(tmp, JSON.stringify({source:'fusion',pid:process.pid,writer,at_ms:now,
                rows:written,queued:queue.length,dropped,errors,last_error:lastError,bytes:total,limit_bytes:limit}),
                {mode:0o600});
            await fs.rename(tmp,dest);
        }
    } catch(e) { error(e); }
    finally { busy=false; }
}
setInterval(flush,350).unref();

export function logFusion(input,out,stage) {
    try {
        if (queue.length>=1024) { dropped++; return; }
        const {now,task,stereo:s,feed,uwb,config:c}=input;
        const ob=out.observation, tr=out.tracker;
        const rel = p=>p?.valid ? [p.right_m,p.forward_m] : null;
        const sides = [1,2].map(k=>{
            const v=feed?.views?.[k];
            return v ? {camera:k+1,capture_ms:v.ts,age_ms:now-v.ts,score:v.score,box:v.box,
                        xy_m:v.xy,ray:v.ray} : null;
        });
        queue.push({schema:1,kind:'fusion',source:'fusion',writer,row_no:++seq,dropped_total:dropped,
            stage,wall_ms:now,mono_ns:String(process.hrtime.bigint()),target:input.target,
            request_id:task?.request_id??s?.task_request_id??null,generation:task?.generation??s?.task_generation??null,
            worker:task?.worker_state,owners:task?.owners,model:task?.model_id??s?.model_id,
            status:out.status,reason:out.reason,mode:tr?.mode,guidance_source:ob?.source??null,
            camera:tr?.camera??(ob?.source?.includes('vision')||ob?.source==='stereo'?1:null),
            frame_id:ob?.contributors?.stereo_frame_id??(ob?.source==='stereo'?ob.frame_id:null),
            capture_ms:ob?.contributors?.stereo_captured_at_ms??(ob?.source==='stereo'?ob.captured_at_ms:null),
            used_xy_m:rel(ob?.position),measured_xy_m:rel(ob?.measured_position),
            uwb:out.uwb,uwb_frame_id:uwb?.frame_id,uwb_capture_ms:uwb?.captured_at_ms,
            matched_uwb_ms:ob?.contributors?.uwb_captured_at_ms,matched_uwb_id:ob?.contributors?.uwb_frame_id,
            vision:out.vision,skew_ms:out.skewMs,delta_m:out.distanceDifferenceM,
            delta_deg:out.bearingDifferenceDeg,vision_contribution:out.visionContribution,
            primary:s?{frame_id:s.frame_id,capture_ms:s.captured_at_ms,age_ms:now-s.captured_at_ms,
                status:s.status,selection:s.selection_reason,score:s.model_confidence,depth_valid:s.depth_valid,
                request_id:s.task_request_id,generation:s.task_generation}:null,
            feed_ms:feed?.at,feed_request:feed?.request,feed_generation:feed?.generation,views_02_03:sides,
            limits:{max_age_ms:input.maxAgeMs,vision_timeout_ms:c.visionTimeoutMs,
                min_confidence:c.minConfidence,max_skew_ms:c.maxSkewMs,max_bearing_deg:c.maxBearingDifferenceDeg,
                max_distance_m:c.maxDistanceDifferenceM}});
    } catch { dropped++; }
}
