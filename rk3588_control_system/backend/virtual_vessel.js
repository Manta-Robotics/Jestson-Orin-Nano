// Sensor-neutral target state. Input is a validated metric observation in hull
// coordinates, timestamped at capture. There is no autonomous propagation to control.
const RAD=Math.PI/180;
const length=p=>Math.hypot(...p);
const separation=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const heading=p=>(Math.atan2(p[0],p[1])/RAD+360)%360;
export const turn=([x,y],a)=>[x*Math.cos(a)+y*Math.sin(a),y*Math.cos(a)-x*Math.sin(a)];
// Position and velocity in a yaw-stabilized relative frame. Translation is already
// contained in measured relative velocity. No filter clock is a sensor timestamp.
function updateMotion(old,xy,at,yaw,cam,now,key,prefiltered) {
    const p=turn(xy,yaw??0);
    // An older exposure may arrive after a radio fix. Use arrival intervals for gain,
    // retain capture time for expiry and never observe the same frame twice.
    const dt=old ? Math.max(.015,(now-old.arrival)/1000) : Infinity;
    const meta={at,yaw,cam,key,arrival:now};
    if (!old || dt>.40 || (old.yaw==null)!==(yaw==null) || separation(p,old.p)>2.25)
        return {p,v:[0,0],...meta};
    const predict=old.p;
    const residual=p.map((x,i)=>x-predict[i]);
    // An already stabilized fix has its own transition model and does not
    // need a second slew limiter. Velocity estimation remains bounded.
    const alpha=prefiltered ? 1 : Math.min(1-Math.exp(-dt/.115),(.08+dt*2.35)/Math.max(.01,length(residual)));
    const v=old.v.map((x,i)=>x*.68+residual[i]*alpha*.32/Math.max(dt,.055));
    const cap=Math.max(1,length(v)/1.8);
    return {p:predict.map((x,i)=>x+residual[i]*alpha),v:v.map(x=>x/cap),...meta};
}


// xy = [starboard, bow] metres. yaw is clockwise from north, in radians.
// Propagate history immutably: a diagnostics read can fork without changing control.
export function observeTarget(old,{id,xy,at,yaw,cam,now,key,source,prefiltered=false}) {
    if (!id || !Array.isArray(xy) || xy.length!==2 || !xy.every(Number.isFinite)
        || !(at>0 && at<=now) || now-at>500 || (yaw!=null && !Number.isFinite(yaw)))
        throw new RangeError('Invalid target measurement');
    if (old?.id!==id || old && now<old.arrival) old=null;
    const next=updateMotion(old,xy,at,yaw,cam,now,key,prefiltered);
    const sample=turn(next.p,-(yaw??0));
    const last=old?.history.at(-1);
    let history=(old?.history??[]).filter(p=>now-p.t<4000);
    if (last && (now-last.t<90 || at<=last.measuredAt)) history=history.slice(0,-1);
    history=[...history,{t:now,measuredAt:at,x:sample[0],y:sample[1],source}].slice(-40);
    return {...next,id,source,history};
}

// Bounded smoothing of a real point. A direct fallback, timestamp mismatch or
// disagreement must return the latest measurement. Never pass display projection here.
export function guidancePoint(h,xy,at,key,smooth) {
    if (!h || !smooth || h.key!==key || h.at!==at) return xy;
    const filtered=turn(h.p,-(h.yaw??0));
    const gap=separation(filtered,xy);
    if (gap<=0 || gap>=1.25 || Math.abs((heading(filtered)-heading(xy)+540)%360-180)>=15) return xy;
    const gain=Math.min(1,.45/gap);
    const corrected=xy.map((v,i)=>v+(filtered[i]-v)*gain);
    return length(corrected)>.2 ? corrected : xy;
}

export function targetSnapshot(h,{now,yaw,nav,position,projected,coast,at}) {
    if (!h || (!position && !coast)) return null;
    const recent=(ts,age)=>Number.isFinite(ts) && ts<=now && now-ts<=age;
    const stable=h.history.length>=3 && now-h.history[0].t>=250 && recent(h.at,450);
    const v=turn(h.v,-(yaw??h.yaw??0));
    const speed=length(v);
    const absolute=stable && yaw!=null && h.yaw!=null && nav?.gps?.fixType>=3 && nav.ekf?.healthy===true
        && recent(nav.ekf.updatedAt,800) && recent(nav.velocity?.updatedAt,400)
        && recent(nav.gps.updatedAt,1500) && [nav.velocity.vx,nav.velocity.vy].every(Number.isFinite);
    const ground=absolute ? [h.v[0]+nav.velocity.vy,h.v[1]+nav.velocity.vx] : null;
    return {id:h.id,state:coast?'coasting':'measured',measuredAt:at??h.at,position:position??null,
        displayXY:projected,relativeVelocityMps:stable?v:null,relativeSpeedMps:stable?speed:null,
        relativeCourseDeg:stable && speed>=.18 ? heading(v):null,
        velocityEastNorthMps:ground,speedMps:ground?length(ground):null,
        courseDeg:ground && length(ground)>=.18 ? heading(ground):null,headingDeg:null,
        history:h.history};
}
