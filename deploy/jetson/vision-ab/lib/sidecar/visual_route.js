import { angle, body, dot, minus, norm, plus, scale, wrap } from './visual_motion.js';
import { turn } from '../backend/virtual_vessel.js';

const unit = v => scale(v,1/Math.max(norm(v),1e-8));
const normal = v => [v[1],-v[0]];
function along(points,d) {
    for (let i=points.length-1;i>0;i--) {
        const v=minus(points[i-1],points[i]), step=norm(v);
        if (step>0 && d<=step) return {p:plus(points[i],scale(v,d/step)),i};
        d-=step;
    }
    return null;
}
function crossTrackGuide(path,goal) {
    // Project the own origin onto the finite path. Advance along its arc, not through a bend.
    let error=Infinity, nearest=null, start=0;
    for (let i=1;i<path.length;i++) {
        const a=path[i-1], v=minus(path[i],a);
        const q=plus(a,scale(v,Math.min(1,Math.max(0,-dot(a,v)/Math.max(dot(v,v),1e-9)))));
        if (norm(q)<error) { error=norm(q); nearest=q; start=i; }
    }
    if (!nearest) return goal;
    const route=[nearest,...path.slice(start)].reverse();
    return along(route,.7)?.p ?? goal;
}

export function planRoute(history,pose,{mode='rear',distance=3,safety=.8}={}) {
    const trail=history.map(h=>body(h.p,pose));
    const empty=reason=>({mode,distance,trail,reason,active:false,path:[],goal:null,guide:null});
    if (!['rear','left','right','side'].includes(mode) || ![distance,safety].every(Number.isFinite)
        || safety<0 || distance<=safety+.2 || distance>10) return empty('settings');
    if (history.length<4) return empty('short_history');
    // A yaw-only track is useful to inspect but has no absolute leader course.
    const recent=history.filter(h=>history.at(-1).ts-h.ts<=1400);
    const seconds=(recent.at(-1).ts-recent[0].ts)/1000;
    if (recent.length<4 || seconds<.65) return empty('short_history');
    const net=minus(recent.at(-1).p,recent[0].p);
    const speed=norm(net)/seconds;
    if (speed<.2 || speed>3) return empty('course_unknown');
    const course=turn(unit(net),-pose.yaw), right=normal(course);
    const target=trail.at(-1);
    const side=mode==='side' ? (dot(target,right)>0?'left':'right') : mode;
    const sign=side==='left'?-1:1;
    let path,goal,phase;
    if (mode==='rear') {
        const back=along(trail,distance);
        if (!back) return empty('short_trail');
        goal=back.p;
        path=[...trail.slice(0,back.i),goal];
        phase='trail';
    } else {
        const offset=scale(right,sign*distance);
        const slot=plus(target,offset);
        const lateral=dot(slot,right);
        const opposite=sign*dot(target,right)>.25;
        if (opposite) return empty('wrong_flank');
        const enter=Math.abs(lateral)>.45*distance;
        const retreat=enter ? Math.max(safety+.5,.75*distance) : 0;
        goal=minus(slot,scale(course,retreat));
        phase=enter?'astern':'parallel';
        path=[];
        for (let i=0;i<trail.length;i++) {
            const a=trail[Math.max(0,i-3)], b=trail[Math.min(trail.length-1,i+3)];
            if (norm(minus(b,a))<.12) continue;
            const tangent=unit(minus(b,a));
            const q=plus(trail[i],scale(normal(tangent),sign*distance));
            if (dot(minus(q,goal),course)<-.1) path.push(q);
        }
        path.push(goal);
        const half=recent[Math.floor(recent.length/2)];
        const v1=minus(half.p,recent[0].p),v2=minus(recent.at(-1).p,half.p);
        if (Math.min(norm(v1),norm(v2))>.1 && Math.abs(wrap(angle(v1)-angle(v2)))*distance>norm(net)*.45)
            return empty('tight_turn');
    }
    // Include a tangent feed-forward when abreast so steering is defined at zero slot error.
    const aim=crossTrackGuide(path,goal);
    const guide=norm(aim)<.4 ? plus(aim,scale(course,.6)) : aim;
    const headingErrorDeg=angle(guide)*180/Math.PI;
    const ready=pose.metric===true && guide[1]>0 && norm(minus(goal,target))>safety;
    return {mode:side,distance,phase,trail,path,goal,guide,headingErrorDeg,
        courseDeg:pose.metric?angle(course)*180/Math.PI:null,
        speedMps:pose.metric?speed:null,alongErrorM:dot(goal,course),crossErrorM:dot(goal,right),
        active:ready,reason:!pose.metric?'relative_only':ready?'ready':'outside_forward'};
}
