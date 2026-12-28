// Local axes are starboard, bow at the visual odometry origin. All times are exposure ms.
import { turn } from '../backend/virtual_vessel.js';

export const plus = (a,b) => a.map((v,i)=>v+b[i]);
export const minus = (a,b) => a.map((v,i)=>v-b[i]);
export const scale = (a,k) => a.map(v=>v*k);
export const norm = a => Math.hypot(...a);
export const dot = (a,b) => a.reduce((s,x,i)=>s+x*b[i],0);
export const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
export const angle = a => Math.atan2(a[0],a[1]);
export const body = (p,pose) => turn(minus(p,pose.xy),-pose.yaw);
export const local = (p,pose) => plus(turn(p,pose.yaw),pose.xy);
export const vector = (a,n=2) => Array.isArray(a) && a.length===n && a.every(Number.isFinite);
const transpose = A => A[0].map((_,k)=>A.map(row=>row[k]));
const product = (A,B) => {
    const cols=transpose(B);
    return A.map(row=>cols.map(c=>dot(row,c)));
};
const diagonal = values => values.map((v,i)=>values.map((_,j)=>i===j?v:0));

// Constant velocity EKF. Only the posterior at a real exposure is retained.
// A render tick always predicts from this posterior, never from the last render.
export class VisualMotion {
    constructor(p,ts,sigma) {
        this.x=[...p,0,0];
        this.P=diagonal([sigma*sigma,sigma*sigma,1,1]);
        this.ts=ts;
    }
    predict(ts) {
        const dt=(ts-this.ts)/1000;
        if (!Number.isFinite(dt) || dt<0 || dt>.5) return null;
        const F=[[1,0,dt,0],[0,1,0,dt],[0,0,1,0],[0,0,0,1]];
        const G=[[dt*dt/2,0],[0,dt*dt/2],[dt,0],[0,dt]];
        const Q=product(G,transpose(G));
        const next=Object.create(VisualMotion.prototype);
        next.ts=ts;
        next.x=F.map(row=>dot(row,this.x));
        next.P=product(product(F,this.P),transpose(F)).map((row,i)=>row.map((x,j)=>x+4*Q[i][j]));
        return next;
    }
    get point() { return this.x.slice(0,2); }
    get sigma() { return Math.sqrt(Math.max(this.P[0][0],this.P[1][1],0)); }
    scalar(H,error,variance) {
        const v=this.P.map(row=>dot(row,H));
        const S=dot(H,v)+variance;
        this.x=plus(this.x,scale(v,error/S));
        this.P=this.P.map((row,i)=>row.map((x,j)=>x-v[i]*v[j]/S));
    }
    depth(p,sigma) {
        this.scalar([1,0,0,0],p[0]-this.x[0],sigma**2);
        this.scalar([0,1,0,0],p[1]-this.x[1],sigma**2);
    }
    bearing(origin,theta) {
        const d=minus(this.point,origin), r2=dot(d,d);
        if (r2<.09) return;
        this.scalar([d[1]/r2,-d[0]/r2,0,0],wrap(theta-angle(d)),.055**2);
    }
}

// Only interpolate within the same visual map. Never extrapolate old poses through a reset.
export function poseAt(poses,at) {
    if (!poses.length) return null;
    const b=poses.find(p=>p.ts>=at), a=poses.findLast(p=>p.ts<=at);
    if (!a || !b) return Math.abs((a??b).ts-at)<=110 ? (a??b) : null;
    if (b.ts===a.ts) return a;
    if (b.ts-a.ts>320) return null;
    const f=(at-a.ts)/(b.ts-a.ts);
    return {...a,ts:at,xy:plus(a.xy,scale(minus(b.xy,a.xy),f)),yaw:a.yaw+wrap(b.yaw-a.yaw)*f};
}
