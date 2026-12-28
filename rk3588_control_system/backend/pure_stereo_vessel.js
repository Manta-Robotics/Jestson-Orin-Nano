// 船体任务专用。输入均为实测值，禁止取 UWB、预览补点或无距离的射线。
// 统一在 02 光心中点的船体平面工作，内部用 [右, 前]，输出使用 body_frd。
import { primary } from './vessel_tracker.js';
import { stereoDiagnostics } from './relative_position_control.js';
import { nearby } from './stereo_follow_gap.js';

import { LIFE, fresh, compatible, fuseViews, exposePoint } from './stereo_fusion.js';
import { installedRig } from './stereo_rig.js';

const HANDOFF = 400;
const CAL = 'manta-vessel-3cam-20261217';
const labels = ['01 左侧副双目', '02 主双目', '03 右侧副双目'];
const id = v => typeof v === 'string' && v.length > 0 && v.length <= 160;
const vector = (a,n) => Array.isArray(a) && a.length === n && a.every(Number.isFinite);
const identity = m => JSON.stringify([m.camera, m.stream, m.track]);
const replayed = (h,m) => h && (m.ts < h.ts || (m.ts === h.ts &&
    (m.frame !== h.frame || identity(m) !== identity(h) || m.xy.some((x,i)=>x !== h.xy[i]) || m.down_m !== h.down_m))
    || (m.ts !== h.ts && m.frame === h.frame && m.stream === h.stream));
const consecutive = (a,b) => a && identity(a) === identity(b) && b.ts > a.ts
    && b.ts-a.ts <= HANDOFF && a.frame !== b.frame && compatible(a,b);

function epoch(t) {
    if (t?.target_type !== 'vessel' || !t.owners?.includes('follow') || !id(t.request_id)
        || !Number.isSafeInteger(t.generation) || !(t.requested_at_ms > 0) || !id(t.model_id)
        || t.worker_state !== 'ready' || t.loaded?.target_type !== 'vessel'
        || t.loaded.model_id !== t.model_id || !id(t.loaded.stream_epoch)
        || t.loaded.sensor_id !== 'stereo-front') return null;
    return JSON.stringify([t.request_id,t.generation,t.model_id,t.loaded.stream_epoch]);
}

// 2D continuity is evidence of identity only. It carries no motion or range.
function connectedBox(a,b) {
    if (!a || !b || identity(a)!==identity(b) || b.ts<a.ts || b.ts-a.ts>350) return false;
    if (a.ts===b.ts) return a.frame===b.frame && a.box.every((v,i)=>v===b.box[i]);
    if (a.frame===b.frame) return false;
    const [l,t,r,d]=a.box, [x,y,u,v]=b.box;
    const area=(r-l)*(d-t)+(u-x)*(v-y);
    const intersection=Math.max(0,Math.min(r,u)-Math.max(l,x))*Math.max(0,Math.min(d,v)-Math.max(t,y));
    return intersection>0 && intersection/(area-intersection)>=.4;
}

function readCamera(k, task, s, feed, now, diag, rig, seen) {
    const reject = reason => { diag.reason = reason; return null; };
    let m;
    if (k === 0) {
        if (!s || s.task_request_id !== task.request_id || s.task_generation !== task.generation ||
            s.stream_epoch !== task.loaded.stream_epoch || s.model_id !== task.model_id) return reject('no_frame');
        if (s.selection_reason === 'ambiguous') return reject('ambiguous');
        if (s.status !== 'detected') return reject('no_target');
        const p = primary(s,null,now,LIFE);
        if (!p || (s.depth_valid !== true && s.depth_valid !== false)) return reject(fresh(s.captured_at_ms,now) ? 'no_depth' : 'stale');
        m = {...p, camera:1, track:s.track_id, stream:s.stream_epoch};
    } else {
        if (!feed || feed.request !== task.request_id || feed.generation !== task.generation
            || !fresh(feed.at,now) || !Array.isArray(feed.views) || feed.views.length !== 3) return reject('no_frame');
        const d = feed.diagnostics?.[k];
        m = feed.views[k];
        if (!m) return reject(d?.reason || 'no_target');
        if (d?.method) diag.method = d.method;
        if (m.camera !== k+1 || m.observed !== true || m.calibration !== CAL || !id(m.frame)
            || !/^\d+$/.test(m.frame) || Number(m.frame.slice(0,-6)) !== m.ts || m.ts > feed.at
            || !id(m.stream) || !engineMatches(task, m)) return reject('source_mismatch');
    }
    diag.ageMs = now - m.ts;
    diag.score = m.score;
    if (!fresh(m.ts,now) || m.ts < task.requested_at_ms) return reject('stale');
    if (!id(m.track) || !id(m.frame) || !vector(m.box,4) ||
        m.box[2] <= m.box[0] || m.box[3] <= m.box[1]) return reject('untracked');
    if (!Number.isFinite(m.score) || m.score < .60 || m.score > 1) return reject('low_confidence');
    const missing = k===0 ? s.depth_valid===false : m.xy===null;
    const why = feed?.diagnostics?.[k]?.reason;
    const matchMiss = k===0 || ['match_rejected','no_match','no_depth'].includes(why);
    if (k===1 && !rig && missing && matchMiss && m.stereo02) {
        const fix=m.stereo02;
        const near=fix.method==='near02';
        if (fix.frame!==m.frame || (!near && fix.method!=='hull02') || !Number.isInteger(fix.support)
            || (near ? fix.support<6 || fix.support>30 : fix.support<3 || fix.support>15)
            || !vector(fix.xy,2)
            || !Number.isFinite(fix.eye_m) || fix.eye_m<.45 || fix.eye_m>6.5)
            return reject('invalid_measurement');
        if (near) {
            const dist=Math.hypot(...fix.xy);
            if (why!=='no_depth' || diag.method!=='near02' || m.ray!==null
                || !Number.isFinite(fix.width_m) || fix.width_m<.24 || fix.width_m>.31
                || dist<.62 || dist>.92 || Math.abs(dist-fix.eye_m)>.032
                || m.box[2]-m.box[0]<145 || m.box[2]-m.box[0]>300
                || m.box[3]-m.box[1]<46 || m.box[3]-m.box[1]>155)
                return reject('invalid_measurement');
        }
        m={...m,xy:fix.xy};
        diag.method=fix.method;
        diag.support=fix.support;
    }
    if ((k===1 || k===2) && !rig && missing && m.stereo_patch) {
        const p=m.stereo_patch, d=feed.diagnostics?.[k];
        const miss=['match_rejected','no_match'].includes(why) && d?.background===false;
        const background=k===2 && why==='depth_range' && d?.background===true
            && Number.isFinite(d.initial_corrected_px) && d.initial_corrected_px<=0;
        if ((!miss && !background) || m.stereo02 || p.frame!==m.frame || p.camera!==m.camera
            || p.track!==m.track || p.method!=='patch_range' || d?.method!==p.method || d.initial_reason!==why
            || !Number.isInteger(p.support) || !Number.isInteger(p.votes) || p.support<8
            || p.support>p.votes || p.votes>66 || 5*p.support<3*p.votes
            || !Number.isInteger(p.rows) || p.rows<3 || p.rows>6
            || typeof p.wide!=='boolean' || d.wide!==p.wide
            || (p.wide && (k!==2 || p.votes>42 || p.support<16 || 3*p.support<2*p.votes
                || p.rows<4 || p.span<.36 || m.box[2]-m.box[0]<64 || m.box[2]-m.box[0]>=120))
            || !Number.isFinite(p.span) || p.span<.30 || p.span>.82
            || ['support','votes','rows','span'].some(key=>p[key]!==d[key])
            || !vector(p.xy,2) || !vector(m.ray,4) || !Number.isFinite(p.eye_m) || p.eye_m<.45 || p.eye_m>6.5
            || Math.abs(Math.hypot(m.ray[2],m.ray[3])-1)>1e-6
            || p.xy.some((value,i)=>Math.abs(value-m.ray[i]-p.eye_m*m.ray[i+2])>1e-5))
            return reject('invalid_measurement');
        m={...m,xy:p.xy};
        diag.method=p.method;
        diag.support=p.support;
    }
    if (!vector(m.xy,2)) {
        if (missing && matchMiss && Number.isSafeInteger(m.ts) && (k===0 || Number.isSafeInteger(feed.at)))
            seen?.(m);
        const reason = k && feed.diagnostics?.[k]?.reason;
        return reject(reason && reason !== 'measured' ? reason : 'no_depth');
    }
    if (rig) {
        // 01 is already in the optical frame of its first raw sensor. 02/03
        // carry independent triangulations bound to the installed rig digest.
        const body = k===0 ? rig.transform(1,s.diagnostics.xyz_camera_m,rig.digest)
            : rig.transform(k+1,m.optical?.xyz_camera_m,m.optical?.rig_sha256);
        if (!body) return reject('calibration_missing');
        m = {...m,...body};
    }
    const [right_m,forward_m] = m.xy;
    const range = Math.hypot(right_m,forward_m);
    // Body Y is signed, even when the target is in front of a side camera.
    if (!Number.isFinite(range) || range > 6.5) return reject('outside');
    if (range < .35) return reject('too_close');
    diag.reason = 'measured';
    return {...m, position:{frame:'body_frd',valid:true,right_m,forward_m,down_m:m.down_m ?? 0,calibration_id:rig?.id ?? CAL},
        captured_at_ms:m.ts};
}

// 只有与本机已核验的 02/03 推理引擎一致才开放新通道。换模型时需复核并更新。
export const SIDE_ENGINE_SHA = '981e430791855385db3c19a3303bfc4a20926b78af6c2e65b1bec099551fa739';
export const CALIBRATED_SHA = 'b42da89718964d8845554a86c4d158983a40bb57c443daed78efad6b94b05f8e';
function engineMatches(task,m) {
    if (task.model_id !== 'vessel') return false;
    if (m.stereo02?.method === 'near02') {
        return m.camera === 2 && m.xy === null && m.ray === null && m.engine_sha === CALIBRATED_SHA;
    }
    return m.engine_sha === SIDE_ENGINE_SHA || m.engine_sha === CALIBRATED_SHA;
}

export class PureStereoVessel {
    constructor(rig=installedRig) { this.rig=rig; this.serial = 0; this.reset(); }
    reset() {
        this.key = this.lock = this.current = this.preview = null;
        this.channels = [];
        this.visual = null;
        this.prior = [];
        this.known = new Map();
        this.high = [];
        this.referenceHigh = [];
        this.now = 0;
        this.reason = 'waiting_task';
    }
    // 只读视图不增加确认帧。时效按采集时间计算，重读文件不会刷新。
    read(task, now) {
        const active = this.key && this.key === epoch(task) && now >= this.now;
        const m = active && this.current;
        const live = m && fresh(m.ts,now);
        // In measured control mode the displayed point must match the accepted frame.
        const display = this.rig?.control
            ? m?.display ?? {kind:this.reason}
            : this.preview;
        const observation = live ? {
            schema_version:1, source:'stereo', sensor_id:'stereo-rig', target_type:'vessel',
            task_request_id:task.request_id, task_generation:task.generation, model_id:task.model_id,
            stream_epoch:task.loaded.stream_epoch, track_id:this.rigTrack,
            frame_id:m.fusion ? m.frame : m.camera + ':' + m.frame, captured_at_ms:m.ts, age_ms:now-m.ts,
            camera:m.camera, camera_label:m.fusion ? '融合 '+m.fusion.contributors.map(c=>'0'+c).join('+') : labels[m.camera-1],
            ...(m.fusion ? {fusion:m.fusion} : {}), camera_frame_id:m.frame,
            camera_track_id:m.track, camera_stream_epoch:m.stream, engine_sha:m.engine_sha,
            status:'detected', depth_valid:true, model_confidence:m.score, position:{...m.position}
        } : null;
        const reason = !active ? 'waiting_task' : live ? 'measured' : m ? 'stale' : this.reason;
        return {...stereoDiagnostics(observation,now,LIFE), evaluatedAt:now,
            stereoRig:{camera:observation?.camera ?? null,label:observation?.camera_label ?? null,
                display:exposePoint(active ? display : null,now),
                fusedControl:!!this.rig?.control, ttlMs:live ? LIFE-observation.age_ms : 0, reason, channels:active ? this.channels : []}};
    }
    // Only measured, independently transformed, mutually agreeing cameras.
    // At least two current exposures are required. An overlapping old exposure
    // cannot count as a second confirmation in FollowAcquisition.
    acceptFusion(task,rows,f,now,stop) {
        if (this.channels.some(d=>d.reason==='too_close')) return stop('too_close');
        if (f.kind!=='fused') return stop(f.kind==='conflict'?'conflict':'need_pair');
        if (![f.x,f.y,f.down_m].every(Number.isFinite) || Math.hypot(f.x,f.y)<.35) return stop('too_close');
        const used=f.contributors.map(c=>rows[c-1]);
        const old=this.lock;
        const frame='rig:'+used.map(r=>r.camera+'@'+r.frame).join('|');
        const m={camera:null,frame,display:this.preview,ts:f.ts,captured_at_ms:f.ts,xy:[f.x,f.y],down_m:f.down_m,
            position:{valid:true,frame:'body_frd',right_m:f.x,forward_m:f.y,down_m:f.down_m,calibration_id:this.rig.id},
            score:Math.min(...used.map(r=>r.score)),stream:task.loaded.stream_epoch,
            fusion:{contributors:f.contributors,rejected:f.rejected,skew_ms:f.skew_ms,residual_rms_m:f.residual_rms_m,
                rig_sha256:this.rig.digest,inputs:used.map(r=>({camera:r.camera,frame:r.frame,ts:r.ts,track:r.track,
                    stream:r.stream,mount_id:this.rig.mountIds[r.camera-1]}))}};
        if (old && now-old.ts<=LIFE+HANDOFF) {
            if (used.some(r=>this.known.has(r.camera) && this.known.get(r.camera)!==identity(r)))
                return stop('track_changed');
            if (!used.some(r=>old.fusion.contributors.includes(r.camera))) return stop('confirming_handoff');
            if (frame===old.frame) {
                this.current=old;
                return this.read(task,now);
            }
            if (m.ts<=old.ts || used.some(r=>old.fusion.inputs.some(q=>q.camera===r.camera && q.ts>=r.ts))) {
                if (fresh(old.ts,now) && old.fusion.contributors.every(c=>f.contributors.includes(c))
                    && compatible(old,m)) this.current=old;
                return this.current ? this.read(task,now) : stop('confirming_handoff');
            }
            if (!nearby(old,m) || !compatible(old,m)) return stop('position_jump');
            if (used.some(r=>!this.known.has(r.camera) && !r.previous)) return stop('confirming_handoff');
        } else {
            this.known.clear();
            this.rigTrack='rig-'+(++this.serial)+'-fused-'+m.ts;
        }
        for (const r of used) this.known.set(r.camera,identity(r));
        m.track=this.rigTrack;
        this.current=this.lock=m;
        return this.read(task,now);
    }
    step(task,s,feed,now) {
        const key = epoch(task);
        if (!key || this.key !== key || now < this.now) this.reset();
        if (!key) return this.read(task,now);
        this.key = key;
        this.now = now;
        this.current = null;
        this.channels = labels.map((label,k)=>({camera:k+1,label}));
        this.preview=null;
        const stop = reason => { this.reason=reason; return this.read(task,now); };
        if (this.rig?.invalid) return stop('calibration_missing');
        const controlRig=this.rig?.control ? this.rig : null;
        const reference = [];
        let visible=null;
        const rows = this.channels.map((diag,k)=>{
            const m = readCamera(k,task,s,feed,now,diag,controlRig,hit=>{
                if (this.lock?.camera===hit.camera) visible=hit;
            });
            if (!controlRig) {
                const p=this.rig ? readCamera(k,task,s,feed,now,{},this.rig) : m;
                if (p && !replayed(this.referenceHigh[k],p)) {
                    reference.push(p);
                    this.referenceHigh[k]=p;
                }
                if ((k===0 && !Number.isSafeInteger(s?.captured_at_ms)) ||
                    (k>0 && !Number.isSafeInteger(feed?.at))) {
                    if (m) diag.reason='preview_only';
                    return null;
                }
            }
            if (!m) return null;
            if (replayed(this.high[k],m)) {
                diag.reason = 'replayed';
                return null;
            }
            this.high[k] = m;
            // 保留相邻两帧的确认结果，不能把同一帧反复轮询当成两帧。
            const prev = this.prior[k];
            m.previous = prev?.ts === m.ts ? prev.previous : consecutive(prev,m) ? {ts:prev.ts,xy:prev.xy} : null;
            return m;
        });
        this.prior = rows;
        const f = fuseViews(controlRig ? rows : reference,now);
        this.preview = {...f,estimated:!this.rig,calibration_id:this.rig?.id ?? 'planar-20261217'};
        if (this.rig?.control) return this.acceptFusion(task,rows,f,now,stop);

        // Reference and measured preview are read-only. Legacy selection
        // retains its original integer-clock and source admission policy.
        const candidates = [rows[1],rows[0],rows[2]].filter(Boolean);
        const old = this.lock;
        if (old && this.visual) {
            const hit=rows[old.camera-1] || visible;
            // Identical UI polls must not renew this chain. A missing/changed
            // detector track, replay, source change or ambiguous sample breaks it.
            this.visual=connectedBox(this.visual,hit) ? hit : null;
        }
        if (this.channels.some(d=>d.reason === 'too_close')) return stop('too_close');
        if (!candidates.length) return stop('no_position');
        // 不能仅因主相机置信度较高，就从两个相互矛盾的位置中选一个。
        if (candidates.some(a=>candidates.some(b=>!compatible(a,b)))) {
            this.prior = [];
            this.visual = null;
            return stop('conflict');
        }
        let m;
        if (old && now-old.ts <= LIFE+HANDOFF) {
            // 只要原相机仍有同一目标的实测就固定来源，避免重叠区域反复切换。
            m = candidates.find(x=>identity(x) === identity(old));
            if (m && m.ts !== old.ts && !nearby(old,m)) return stop('position_jump');
            if (!m) {
                const next = candidates.filter(x=>x.camera !== old.camera && x.ts-old.ts <= HANDOFF && nearby(old,x));
                m = next.find(x=>x.previous && compatible(old,x.previous) &&
                    (!this.known.has(x.camera) || this.known.get(x.camera) === identity(x)));
                if (!m) return stop(next.length ? 'confirming_handoff' : 'track_changed');
            }
        } else if (old && this.visual && candidates.includes(this.visual)) {
            // A long depth gap never extends the lifetime of the last position.
            // Require two NEW fixes of the continuously observed target and
            // bound the return displacement even after a long absence of depth.
            m=this.visual;
            if (Math.hypot(m.xy[0]-old.xy[0],m.xy[1]-old.xy[1])>.30+.0012*HANDOFF) {
                this.visual=null;
                return stop('position_jump');
            }
            if (!m.previous || m.previous.ts<=old.ts ||
                Math.hypot(m.previous.xy[0]-old.xy[0],m.previous.xy[1]-old.xy[1])>.30+.0012*HANDOFF)
                return stop('confirming_depth');
        } else {
            m = candidates[0];
            this.known.clear();
            // 超过短时窗口重新建轨。外层 FollowAcquisition 锁定过的身份不可自动替换。
            this.rigTrack = 'rig-' + (++this.serial) + '-' + m.camera + '-' + m.ts;
        }
        this.visual=m;
        this.known.set(m.camera,identity(m));
        this.current = this.lock = m;
        return this.read(task,now);
    }
}
