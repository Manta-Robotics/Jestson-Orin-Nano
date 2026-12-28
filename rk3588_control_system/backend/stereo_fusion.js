// A tick contains at most one observed target per physical rig. All XY inputs
// are already in metres relative to 02, [starboard, bow]. Never mix raw pixels.
export const LIFE = 450;
const MAX_SKEW = 120;
const finite = Number.isFinite;
export const fresh = (ts,now) => finite(ts) && ts>0 && ts<=now && now-ts<LIFE;
const dist = (a,b) => Math.hypot(a.xy[0]-b.xy[0],a.xy[1]-b.xy[1],
    (a.down_m ?? 0)-(b.down_m ?? 0));
export const compatible = (a,b) => dist(a,b) <= .30 + .0012*Math.abs(a.ts-b.ts);
const ordered = rows => rows.map(r=>r.camera).sort((a,b)=>a-b);

export function fuseViews(rows, now) {
    const valid = rows.filter(r=>r && !r.held && fresh(r.ts,now) && [1,2,3].includes(r.camera)
        && Array.isArray(r.xy) && r.xy.length===2 && r.xy.every(finite)
        && (r.down_m == null || finite(r.down_m)) && Math.hypot(...r.xy)<=6.5);
    if (!valid.length) return {kind:'empty'};
    if (new Set(ordered(valid)).size!==valid.length) return {kind:'conflict'};
    const newest = Math.max(...valid.map(r=>r.ts));
    const group = valid.filter(r=>newest-r.ts<=MAX_SKEW);
    const spatial = group.every(r=>finite(r.down_m));
    if (!spatial && group.some(r=>finite(r.down_m))) return {kind:'conflict'};
    // A-B and B-C without A-C has two equally plausible associations.
    // Require a unique agreeing pair, or full pairwise agreement.
    const pairs = [];
    for (let i=0;i<group.length;i++) for(let j=i+1;j<group.length;j++)
        if (compatible(group[i],group[j])) pairs.push([group[i],group[j]]);
    if (group.length>1 && pairs.length!==1 && pairs.length!==3)
        return {kind:'conflict',rejected:ordered(group)};
    const used = pairs.length===1 ? pairs[0] : group;
    // Confidence measures classification, not range variance. Give each
    // independent exposure equal weight until per-rig covariance is available.
    const mean = getter => used.reduce((sum,r)=>sum+getter(r),0)/used.length;
    const x=mean(r=>r.xy[0]), y=mean(r=>r.xy[1]), down_m=spatial?mean(r=>r.down_m):null;
    const ts=Math.min(...used.map(r=>r.ts));
    return {kind:used.length>1?'fused':'single',x,y,down_m,ts,
        contributors:ordered(used),rejected:ordered(group.filter(r=>!used.includes(r))),
        unsynced:ordered(valid.filter(r=>!group.includes(r))),
        skew_ms:Math.max(...used.map(r=>r.ts))-ts,
        residual_rms_m:used.length>1 ? Math.sqrt(mean(r=>dist(r,{xy:[x,y],down_m})**2)) : null};
}

// The display contract is deliberately separate from control observations.
export function exposePoint(p,now) {
    const live=p && fresh(p.ts,now) && finite(p.x) && finite(p.y);
    if (!live) return {point:null,age_ms:null,ttl_ms:0,fusion:{
        kind:p?.ts?'stale':p?.kind || 'empty',contributors:[],rejected:p?.rejected || [],control_eligible:false}};
    const {x,y,ts,...meta}=p;
    return {point:{x,y},age_ms:now-ts,ttl_ms:ts+LIFE-now,
        fusion:{...meta,captured_at_ms:ts,frame:'body_frd',origin:'02_midpoint',
            estimated:meta.estimated ?? true,control_eligible:false}};
}
