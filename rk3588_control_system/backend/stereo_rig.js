import {readFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
const hash = data => createHash('sha256').update(data).digest('hex');
const files = {side:'data/calibration/stereo-usb-1280x720.npz',
    main:'models/installed/dual-zws20261214-174054/zws20261214-182346/main-optics.json'};
const id = x=>typeof x==='string' && /^[a-zA-Z0-9_.-]{1,96}$/.test(x);
const vector = (x,n)=>Array.isArray(x) && x.length===n && x.every(Number.isFinite);

function rigid(t) {
    if (!Array.isArray(t) || t.length!==4 || !t.every(row=>vector(row,4))
        || t[3].some((x,i)=>x!==Number(i===3))) return false;
    const [[a,b,c],[d,e,f],[g,h,i]]=t;
    const det = a*(e*i-f*h)-b*(d*i-f*g)+c*(d*h-e*g);
    const rows=t.slice(0,3).map(r=>r.slice(0,3));
    return Math.abs(det-1)<1e-4 && rows.every((r,j)=>rows.every((s,k)=>
        Math.abs(r.reduce((sum,x,n)=>sum+x*s[n],0)-Number(j===k))<1e-4));
}

export function compileRig(cfg, digest, optical) {
    if (cfg.schema!==1 || cfg.frame!=='body_frd' || cfg.origin!=='02_midpoint'
        || cfg.units!=='m' || cfg.reference!=='camera_optical_rdf'
        || !['measured_preview','measured_control'].includes(cfg.mode) || !id(cfg.rig_id)
        || cfg.optics?.main?.model!=='pinhole' || cfg.optics?.side?.model!=='fisheye'
        || !Array.isArray(cfg.pairs) || cfg.pairs.length!==3
        || new Set(cfg.pairs.map(p=>p.mount_id)).size!==3) throw Error('invalid rig');
    const matrices=cfg.pairs.map((p,k)=>{
        const key=k===1?'main':'side';
        if (p.camera!==k+1 || p.origin!=='first_raw_eye' || p.optical!==key
            || cfg.optics[key].sha256!==optical[key] || !id(p.mount_id)
            || !rigid(p.T_body_from_camera)) throw Error('invalid camera '+(k+1));
        return p.T_body_from_camera.slice(0,3);
    });
    return {control:cfg.mode==='measured_control',id:cfg.rig_id,digest,
        mountIds:cfg.pairs.map(p=>p.mount_id),
        transform(camera,xyz,version) {
            if (version!==digest || !matrices[camera-1] || !vector(xyz,3) || xyz[2]<=0) return null;
            const [y,x,down_m]=matrices[camera-1].map(row=>
                xyz.reduce((a,b,i)=>a+b*row[i],row[3]));
            return {xy:[x,y],down_m};
        }};
}

export function loadRig() {
    const read=name=>readFileSync(new URL('../'+name,import.meta.url));
    try {
        const bytes=read('data/calibration/stereo-rig.json');
        const cfg=JSON.parse(bytes);
        if (cfg.mode==='reference') return null;
        const optical=Object.fromEntries(Object.entries(files).map(([k,file])=>[k,hash(read(file))]));
        return compileRig(cfg,hash(bytes),optical);
    } catch (error) {
        console.error('Stereo rig unavailable:',error.message);
        return {invalid:true,control:true};
    }
}
export const installedRig = loadRig();
