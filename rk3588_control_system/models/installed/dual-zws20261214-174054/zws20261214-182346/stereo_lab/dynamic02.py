"""02 manual preview only. Port of zws20261226-230238, without PC model loaders or global runtime overrides."""
import json,math
from pathlib import Path
import cv2
import numpy as np
from small_detector import detect_one
import stereo_lab as lab
import manta_preview_xy as mx
from stereo_lab import marked_vessel as marks
from stereo_lab.tracking import SCALE

PROFILE=Path(__file__).resolve().parent.parent
RELEASE='zws20261227-185300'

class MotionLock:
    """02 display only. Never report a prediction as a measurement."""
    def __init__(self,k):
        self.scale=SCALE if k==1 else 1.
        self.seen=-1
        self.ray=self.prev_ray=self.pending_ray=None
        self.ranges=[]
        self.last=self.pending=None
        self.velocity=np.zeros(2)
    def update(self,record,now):
        def miss(reason):
            return dict(reason=reason,xy=None,sample=None,accepted=False)
        age=record.get('age',99999)
        if record.get('reason')!='measured' or not record.get('sensor_clock') or not 0<=age<=400:
            return miss('not_fresh')
        ns=int(record['stamp'])
        if ns<=self.seen:return miss('duplicate')
        self.seen=ns
        t=ns/1e9
        p=np.asarray(record['xy'],float)*(1 if record.get('shared_range') else self.scale)
        if p.shape!=(2,) or not np.isfinite(p).all() or not .20<np.linalg.norm(p)<=5.4 or p[1]<=0:
            return miss('depth_range')
        if self.last and t-self.last[0]>.5:
            self.last=self.pending=None
            self.ranges.clear()
        if self.last:
            dt=t-self.last[0]
            residual=p-(self.last[1]+self.velocity*dt)
            if np.linalg.norm(residual)>.052+.70*dt:
                # Rotation of the rig can move the whole image. Only accept that
                # change when independent motion in both observed eyes agrees.
                if self.ray is None or self.prev_ray is None:return miss('jump')
                delta=self.ray-self.prev_ray
                turn=math.atan2(*p)-math.atan2(*self.last[1])
                dr=abs(np.linalg.norm(p)-np.linalg.norm(self.last[1]))
                recent=[v for s,v in self.ranges if t-s<=1.]
                if len(recent)>=2:
                    dr=min(dr,abs(np.linalg.norm(p)-np.median(recent)))
                if (dr>.10+.28*dt or abs(turn)>.09+2.4*dt or
                        max(abs(delta-turn))>.055 or abs(delta[0]-delta[1])>.045):
                    return miss('jump')
            speed=(p-self.last[1])/dt
            self.velocity=.55*self.velocity+.45*speed
        else:
            old=self.pending
            self.pending=t,p
            before,self.pending_ray=self.pending_ray,self.ray
            if old is None or t-old[0]>.4:return miss('acquiring')
            if np.linalg.norm(p-old[1])>.035+.58*(t-old[0]):
                if before is None or self.ray is None:return miss('acquiring')
                turn=math.atan2(*p)-math.atan2(*old[1])
                delta=self.ray-before
                if (abs(turn)>.09+2.4*(t-old[0]) or max(abs(delta-turn))>.055
                    or abs(delta[0]-delta[1])>.045 or abs(np.linalg.norm(p)-np.linalg.norm(old[1]))>.13):
                    return miss('acquiring')
            self.velocity=(p-old[1])/(t-old[0])
            self.ranges=[(old[0],np.linalg.norm(old[1]))]
        self.ranges=self.ranges[-2:]+[(t,np.linalg.norm(p))]
        self.velocity/=max(1.,np.linalg.norm(self.velocity)/1.1)
        self.prev_ray=self.ray
        self.last=t,p
        self.pending=None
        return dict(accepted=True,reason='measured',xy=np.round(p,3).tolist(),sample=p.tolist())

M={k:np.array(v,float) for k,v in json.loads((PROFILE/'main-optics.json').read_bytes())['matrices'].items()}

def rect(pt,i):
    raw=(np.array([1279.,719.])-pt).reshape(1,1,2)
    return cv2.undistortPointsIter(raw,M['K'+i],M['D'+i],M['R'+i],M['P'+i],(3,40,1e-8))[0,0]

def compact(image,area,weak=False):
    """Find a single compact red feature and refine it from the original colour pixels."""
    first=marks._stud(image,area)
    if first:return first
    x,y,r,b=map(round,area)
    if min(x,y,1280-r,720-b)<12 or r<=x or b<=y:return
    blue,green,red=cv2.split(image[y:b,x:r].astype(np.float32))
    diff=red-np.maximum(blue,green)
    mask=((diff>(14 if weak else 22)) & (red>46)).astype(np.uint8)
    _,_,stat,centers=cv2.connectedComponentsWithStats(mask)
    hits=[]
    for (u,v,w,h,n),(a,c) in zip(stat[1:],centers[1:]):
        if min(u,v,r-x-u-w,b-y-v-h)<=0 or not (10<=n<=225 and 3<=w<=19 and 3<=h<=23 and .30<=w/h<=2.6 and n>=.3*w*h):continue
        if diff[v:v+h,u:u+w].max()<(24 if weak else 42):continue
        ix,iy=x+round(a),y+round(c)
        z=image[iy-8:iy+9,ix-8:ix+9].astype(np.float32)
        weights=np.maximum(0,z[:,:,2]-np.maximum(z[:,:,0],z[:,:,1])-(10 if weak else 15))
        mm=cv2.moments(weights)
        if mm['m00']<330:continue
        hits.append((ix-8+mm['m10']/mm['m00'],iy-8+mm['m01']/mm['m00']))
    if len(hits)==1:return hits[0]

def color_correspondences(eyes,sources,width):
    """Use two uniquely identified studs, stereo patch evidence and the dark hull below them."""
    if not .44<math.dist(*sources)/width<.86:return
    dest=[];scores=[]
    for x,y in sources:
        pt=compact(eyes[1],(x-15,y+5,x+49,y+32),weak=True)
        if not pt:return
        u,v=pt
        if not 10<v-y<26:return
        # Red patches are centred on the measured features, not the grayscale maximum.
        patches=[cv2.cvtColor(cv2.getRectSubPix(im,(25,25),p),cv2.COLOR_BGR2GRAY)
                 for im,p in zip(eyes,[(x,y),pt])]
        if min(p.std() for p in patches)<8:return
        scores.append(float(cv2.matchTemplate(*patches,cv2.TM_CCOEFF_NORMED)[0,0]))
        dest.append(pt)
    if min(scores)<.55 or max(scores)<.84 or sum(scores)<1.57:return
    if abs((dest[0][1]-sources[0][1])-(dest[1][1]-sources[1][1]))>4.5:return
    for eye,pts in zip(eyes,(sources,dest)):
        mid=(np.array(pts[0])+pts[1])*.5
        mid[1]+=.17*width
        hull=cv2.getRectSubPix(eye,(round(width*.32),round(width*.10)),tuple(mid))
        if np.median(hull)>88:return
    return list(zip(dest,scores))

def check_pair(eyes,box,log):
    """Fresh proof of the marked hull using the two red studs, both exposures, board metric fit."""
    cfg=marks.PROFILE
    l,t,r,b=box
    w,h=r-l,b-t
    if not cfg or min(l,t,1280-r,720-b)<12 or not (140<=w<=340 and 44<=h<=190):
        log['reject']='size_or_border'
        return
    points=[];shifts=[];marks_a=[]
    bands=((.03,.38),(.62,.97))
    weak=0
    for lo,hi in bands:
        area=(l+lo*w,t,l+hi*w,t+.68*h)
        src=compact(eyes[0],area)
        if src is None:
            weak+=1
            src=compact(eyes[0],area,weak=True)
        if src is None or weak>1:
            log['reject']='source_mark'
            return
        marks_a.append(src)
    colors=color_correspondences(eyes,marks_a,w)
    if weak and (not colors or min(s for pt,s in colors)<.83):
        log['reject']='source_mark'
        return
    if colors:log['color_lock']=True
    else:gray=[cv2.cvtColor(eye,cv2.COLOR_BGR2GRAY) for eye in eyes]
    quality=[]
    for j,(x,y) in enumerate(marks_a):
        if colors:
            dst,score=colors[j]
        else:
            # Search outside the legacy centre strip, then test reciprocal and rectified geometry.
            hit=mx.peak(*gray,x,y,17,17,dx=15,dy=18,wx=42,wy=11)
            if not hit:
                log['reject']='no_mate'
                return
            u,v,q,gap=hit
            back=mx.peak(gray[1],gray[0],u,v,17,17,dx=-15,dy=-18,wx=42,wy=11)
            closed=back and min(q,back[2])>=.78 and min(gap,back[3])>=.025 and math.hypot(back[0]-x,back[1]-y)<=1.85
            if not closed:
                log['reject']='reciprocal'
                return
            # Refine via the second colour centroid even if the blurred eye loses saturation.
            ix,iy=round(u),round(v)
            z=eyes[1][iy-8:iy+9,ix-8:ix+9].astype(np.float32)
            red=z[:,:,2]-np.maximum(z[:,:,0],z[:,:,1])
            weights=np.maximum(0,red-15)
            mm=cv2.moments(weights)
            if (mm['m00']<400 or (weights>5).sum()<12) and min(q,back[2])>=.94 and min(gap,back[3])>=.06:
                weights=np.maximum(0,red-5)
                mm=cv2.moments(weights)
            if mm['m00']<400 or (weights>5).sum()<12:
                log['reject']='mate_mark'
                return
            dst=(ix-8+mm['m10']/mm['m00'],iy-8+mm['m01']/mm['m00'])
            if math.dist(dst,(u,v))>3.0:
                log['reject']='mate_offset'
                return
            score=min(q,back[2])
        dd=rect((x,y),'1')-rect(dst,'2')
        if not np.isfinite(dd).all() or not (15<dd[0]<100 and abs(dd[1])<=4.5):
            log['reject']='epipolar'
            return
        pt=marks._point((x,y),dst)
        if pt is None:
            log['reject']='disparity'
            return
        points.append(pt)
        shifts.append(np.subtract(dst,(x,y)))
        quality.append([round(float(score),3),round(float(dd[1]),2)])
    span=float(np.linalg.norm(points[0]-points[1])*cfg['factor'])
    log.update(span_m=round(span,4),checks=quality,tilt_deg=round(math.degrees(
        math.atan2(marks_a[1][1]-marks_a[0][1],marks_a[1][0]-marks_a[0][0])),2))
    if abs(points[0][1]-points[1][1])>.09 or np.linalg.norm(shifts[0]-shifts[1])>.08*w:
        log['reject']='span_or_pose'
        return
    dx,dy=np.mean(shifts,axis=0)
    center=None
    if abs(span/cfg['span_m']-1)>.14:
        # Independent point depths can overestimate the length of a rotated rigid target.
        # Check angular extent against a stereo range from the two measured midpoints.
        log['reject']='span_or_pose'
        if not colors or span<cfg['span_m'] or min(s[0] for s in quality)<.70:return
        src_mid=np.mean(marks_a,axis=0)
        center=marks._point(src_mid,src_mid+[dx,dy])
        if center is None:return
        if np.linalg.norm(np.mean(points,axis=0)-center)>.035:return
        dist=np.linalg.norm(center)*cfg['factor']
        theta=abs(mx.bearing(1,*marks_a[1])-mx.bearing(1,*marks_a[0]))
        chord=2*dist*math.sin(theta*.5)
        proj=dist*math.dist(*marks_a)/M['K1'][0,0]
        if abs(chord/cfg['span_m']-1)>.10 or abs(proj/cfg['span_m']-1)>.08:return
        if abs(quality[0][1]-quality[1][1])>3.5:return
        log.update(center_checked=True,chord_m=round(chord,4),projected_m=round(proj,4))
    mate=[float(v) for v in (l+dx,t+dy,r+dx,b+dy)]
    if min(mate[0],mate[1],1280-mate[2],720-mate[3])<2:
        log['reject']='mate_border'
        return
    mid=(center if center is not None else np.mean(points,axis=0))*(cfg['factor']/SCALE)
    log['markers']=[list(a) for a in marks_a]
    log['reject']=None
    return mate,dict(x=float(mid[0]),y=float(mid[1]))

def find_marked(eyes,previous,width):
    """Short-range reacquisition: two fresh red features, both views and a dark hull."""
    x,y=previous
    l=max(0,int(x-1.8*width));r=min(1280,int(x+1.8*width))
    t=max(0,int(y-1.8*width));b=min(720,int(y+1.8*width))
    blue,green,red=cv2.split(eyes[0][t:b,l:r].astype(np.int16))
    c=red-np.maximum(blue,green)
    _,_,s,ct=cv2.connectedComponentsWithStats(((c>19)&(red>45)).astype('uint8'))
    pts=[p+[l,t] for (a,k,w,h,n),p in zip(s[1:],ct[1:]) if 12<=n<=210 and w<22 and h<23
         and n>=.27*w*h and c[k:k+h,a:a+w].max()>35]
    if len(pts)>35:return
    match=None
    for p in pts:
        for q in pts:
            dx,dy=q-p
            if not (.45*width<dx<.82*width and abs(dy)<.38*dx):continue
            cx,cy=(p+q)*.5
            if math.dist(previous,(cx,cy))>1.5*width:continue
            w=dx/.64
            box=[cx-.5*w,cy-.2*w,cx+.5*w,cy+.44*w]
            diag={}
            hit=check_pair(eyes,box,diag)
            if not hit or not diag.get('color_lock'):continue
            if min(m[0] for m in diag['checks'])<.70:continue
            if match:return  # Two plausible vessels are ambiguous.
            match=(box,hit,diag)
    return match

class DynamicLab(lab.LabPreview):
    """Inherit the deployed process, compatibility, conventional fallback, clocks and range gates."""
    def process(self,*args,**kwargs):
        self.info={}
        return super().process(*args,**kwargs)
    def reset(self,epoch):
        super().reset(epoch)
        self.positions[1]=MotionLock(1)
        self.mark_tiles=self.mark_ref=None
        self.hull=HullLock()
        self.observations=0
        self.last_support=0
        self.last_box=None
        self.velocity=np.zeros(2)
        self.info={}
    def remember_box(self,box,stamp):
        c=np.mean(np.reshape(box,(2,2)),axis=0)
        if self.last_box:
            dt=(stamp-self.last_box[0])/1e9
            if .02<=dt<=.40:
                self.velocity=.5*self.velocity+.5*np.clip((c-self.last_box[1])/dt,-550,550)
            else:self.velocity[:]=0
        self.last_box=stamp,c
    def marked_track(self,eyes,stamp):
        if not self.mark_tiles or not 0<stamp-self.mark_tiles[0]<=500_000_000:return
        previous=self.anchors
        self.anchors=self.mark_tiles
        try:
            hits=self.track_pair(eyes,stamp)
        finally:
            self.anchors=previous
        if hits:
            yield dict(score=min(h['quality'] for h in hits),box=hits[0]['box'],
                       source='two_eye_track',crop=False,mate_hit=hits[1]['box'])
    def rays(self,box,mate):
        def bearing(bounds):
            a,b,c,d=bounds
            return mx.bearing(1,(a+c)*.5,(b+d)*.5)
        self.positions[1].ray=np.array([bearing(box),bearing(mate)])
    def scan(self,eyes,stamp):
        # Whole frame first. A predicted location can propose a crop, never provide a coordinate.
        for name in ('full','roi','center','gamma'):
            if name=='roi':
                yield from self.marked_track(eyes,stamp)
                if (self.mark_ref and 0<stamp-self.mark_ref[0]<=500_000_000
                        and 0<stamp-self.last_neural_mark<=1_000_000_000):
                    fresh=find_marked(eyes,*self.mark_ref[1:])
                    if fresh:
                        box,hit,diag=fresh
                        yield dict(score=0.,box=box,source='color_reacquire',crop=False,rescue=(hit,diag))
                if self.hull.reference and 0<stamp-self.last_support<=1_000_000_000 and stamp-self.last_neural_mark<20_000_000_000:
                    hull=self.hull.measure(eyes)
                    if hull:
                        box,mate,q,hdiag=hull
                        yield dict(source='stereo_hull',score=hdiag['ncc'],box=box,crop=False,hull=hull)
            if name!='full' and lab.time.time_ns()-stamp>265000000:return
            if name=='full':
                raw=detect_one(self.detector,eyes[0])
            elif name=='roi':
                if not self.last_box:continue
                dt=(stamp-self.last_box[0])/1e9
                if not 0<dt<.4:continue
                cx,cy=self.last_box[1]+self.velocity*dt
                l=int(np.clip(cx-320,0,640));t=int(np.clip(cy-320,0,80))
                raw=detect_one(self.detector,eyes[0][t:t+640,l:l+640])
                if raw:
                    a,b,c,d=raw['xyxy']
                    if min(a,b,640-c,640-d)<4:continue
                    raw['xyxy']=[a+l,b+t,c+l,d+t]
            else:
                hit=self.center_hit(eyes[0],800 if name=='center' else 640)
                raw=dict(xyxy=hit['box'],confidence=hit['score']) if hit else None
            score=raw['confidence'] if raw else 0.
            self.info['scans'].append([name,round(score,4)])
            if score>=.60:
                yield dict(score=score,box=raw['xyxy'],source=name,crop=name!='full')
            if name=='full':
                # Reuse the original letterbox conversion and the very same inference tensor.
                for i,other in enumerate(getattr(self.detector,'others',()),2):
                    extra=detect_one(lambda canvas:other,eyes[0])
                    if extra and extra['confidence']>=.60:
                        yield dict(score=extra['confidence'],box=extra['xyxy'],source=f'full_{i}',crop=False)
    def detections(self,k,eyes,stamp,pair,selector,project):
        assert k==1 and not selector.other
        self.info=dict(scans=[],paired=False,raw=False,reject='no_detection')
        self.positions[1].ray=None
        for a in self.scan(eyes,stamp):
            if a['source']=='stereo_hull':
                box,mate,q,hdiag=a.pop('hull')
                b=dict(box=mate,score=a['score'],source='stereo')
                if not self.compatible(1,a,b):continue
                self.rays(box,mate)
                self.info=dict(raw=self.info['raw'],scans=self.info['scans'],box=box,mate=mate,score=a['score'],
                               source='stereo_hull',method='stereo_hull',paired=True,reject=None,hull=hdiag)
                self.last_support=stamp
                return dict(a,marker_point=q),b
            tracked=a['source'] in ('two_eye_track','color_reacquire')
            if not tracked:self.info['raw']=True
            self.info.update(box=a['box'],score=a['score'],source=a['source'])
            for field in ('markers','color_lock','tilt_deg','span_m','checks','center_checked','chord_m','projected_m'):
                self.info.pop(field,None)
            if a.get('rescue'):
                original=None
                hit,diag=a.pop('rescue')
                self.info.update(diag)
            else:
                original=marks.match(eyes,a['box'],False)
                hit=original or check_pair(eyes,a['box'],self.info)
            if hit:
                mate,q=hit
                if original:
                    x,y,r,b=a['box']
                    pts=[marks._stud(eyes[0],(x+lo*(r-x),y,x+hi*(r-x),y+.62*(b-y)))
                         for lo,hi in ((.03,.38),(.62,.97))]
                    if all(pts):
                        self.info.update(markers=pts,tilt_deg=round(math.degrees(math.atan2(
                            pts[1][1]-pts[0][1],pts[1][0]-pts[0][0])),2))
                if 'mate_hit' in a and max(abs(x-y) for x,y in zip(a['mate_hit'],mate))>10:continue
                if not tracked:
                    self.anchors=None
                    self.remember(eyes,[a,dict(box=mate,score=a['score'])],stamp)
                    self.observations+=1
                    if self.observations>=3 and (not self.hull.reference or self.observations%15==0):
                        self.hull.learn(eyes,a['box'])
                    self.last_neural_mark=stamp
                    self.mark_tiles=self.anchors
                    self.anchors=None
                if not tracked or a['source']=='color_reacquire':
                    self.mark_ref=(stamp,np.mean(np.reshape(a['box'],(2,2)),axis=0),a['box'][2]-a['box'][0])
                self.info.update(mate=mate,paired=True,method='board_marks' if original else 'color_marks' if self.info.get('color_lock') else 'reciprocal_marks',reject=None)
                self.last_support=stamp
                self.rays(a['box'],mate)
                self.remember_box(a['box'],stamp)
                return dict(a,marker_point=q),dict(box=mate,score=a['score'],source='stereo')
            if tracked:continue
            bb=project(1,pair,a['box'],a['score'],from_right=False)
            if bb:
                b=dict(box=bb,score=a['score'],source='stereo')
                if self.compatible(1,a,b):
                    self.info.update(mate=bb,paired=True,method='board_projection',reject=None)
                    return a,b
        if 0<=lab.time.time_ns()-stamp<lab.DEPTH_MAX_NS:
            pair_hits=self.track_pair(eyes,stamp) or self.night_light(eyes)
            if pair_hits:
                a,b=pair_hits
                self.info.update(box=a['box'],mate=b['box'],paired=True,method=a['source'],reject=None)
                return a,b
        return None,None

def candidates(gray,level):
    small=cv2.resize(gray,(640,360),interpolation=cv2.INTER_AREA)
    mask=cv2.morphologyEx((small<level).astype('uint8'),cv2.MORPH_OPEN,np.ones((5,5),np.uint8))
    _,labels,stats,centers=cv2.connectedComponentsWithStats(mask)
    boxes=[]
    for j,((x,y,w,h,n),cen) in enumerate(zip(stats[1:].tolist(),centers[1:]),1):
        if not (53<=w<=139 and 33<=h<=100 and 1.0<w/h<2.35 and .52<n/(w*h)<.94):continue
        if min(x,y,640-x-w,360-y-h)<10:continue
        tile=(labels[y:y+h,x:x+w]==j).astype(np.float32)
        if np.median(small[y:y+h,x:x+w][tile!=0])>42:continue
        boxes.append((2*cen+0.5,2*w,2*h,cv2.resize(tile,(48,32),interpolation=cv2.INTER_AREA),n,
                      [2*x,2*y,2*(x+w),2*(y+h)]))
    return boxes

def overlap(m,n):
    return np.minimum(m,n).sum()/np.maximum(m,n).sum()

class HullLock:
    def __init__(self):
        self.reference=None
    def learn(self,eyes,box):
        x,y,r,b=box
        v=np.array([(x+r)/2,(y+b)/2])
        found=[obj for obj in candidates(cv2.cvtColor(eyes[0],6),59) if np.linalg.norm(v-obj[0])<.22*(r-x)
               and .66<obj[1]/(r-x)<1.20]
        if len(found)==1:self.reference=found[0]
    def measure(self,eyes):
        if not self.reference:return
        gray=[cv2.cvtColor(im,cv2.COLOR_BGR2GRAY) for im in eyes]
        for level in (59,43,75):
            a,b=[candidates(im,level) for im in gray]
            results=[]
            for left in a:
                if not .52<left[4]/self.reference[4]<1.70 or overlap(left[3],self.reference[3])<.66:continue
                for right in b:
                    match=self.verify(gray,left,right)
                    if match:results.append(match)
            if len(results)>1:return
            if results:return results[0]
    def verify(self,gray,left,right):
        (x,y),w,h,lmask,n,box=left
        (u,v),w2,h2,rmask,n2,mate=right
        if not (-17<u-x<42 and 8<v-y<32 and .69<n2/n<1.30 and .70<w2/w<1.23 and .72<h2/h<1.28):return
        iou=float(overlap(lmask,rmask))
        if iou<.68 or overlap(rmask,self.reference[3])<.64:return
        # A full neighbourhood and its reverse must agree with both independently measured centroids.
        rx,ry=round(.53*w),round(.56*h)
        hit=mx.peak(*gray,x,y,rx,ry,dx=10,dy=19,wx=32,wy=15)
        if not hit:return
        a,b,q,g=hit
        back=mx.peak(gray[1],gray[0],a,b,rx,ry,dx=-10,dy=-19,wx=32,wy=15)
        if not back:return
        cycle=math.dist((x,y),back[:2])
        error=math.dist((u,v),(a,b))
        if min(q,back[2])<.80 or cycle>4 or error>min(11,.06*w):return
        dd=rect((x,y),'1')-rect((a,b),'2')
        # Bound rectification error in the original camera pixels. Wide-angle
        # rectification stretches errors near the edges.
        jac=abs(rect((a,b+.5),'2')[1]-rect((a,b-.5),'2')[1])
        if not np.isfinite(dd).all() or not (15<dd[0]<100 and 0<jac<4):return
        if abs(dd[1])>6 and abs(dd[1])/jac>5.:
            if not (iou>.88 and min(q,back[2])>.88 and cycle<2. and abs(dd[1])<12):return
            # A vertically smeared silhouette has more uncertainty in y.
            # Only use it with strong reciprocal and segmentation evidence.
            l,t,r,bot=box
            region=gray[0][t-12:bot+12,l-12:r+12]
            blur=cv2.Laplacian(cv2.GaussianBlur(region,(3,3),.65),cv2.CV_32F).var()
            bound=min(8.,.075*h) if blur<50 and error<6 else 6.
            if abs(dd[1])/jac>bound:return
        # Bound the influence of the independent centroid. Raw NCC favours
        # high-contrast edges, especially when the two eyes differ in focus.
        disparity_x=a+np.clip((u-a)*.5,-2.,2.)
        p=marks._point((x,y),(disparity_x,b))
        if p is None:return
        p=p*marks.PROFILE['factor']
        # Apparent hull width vs actual distance must agree with the marked reference scale.
        scale=math.hypot(*p)*math.sqrt(n*4)/602.218
        if not .115<scale<.285:return
        log=dict(ncc=round(min(q,back[2]),3),cycle=round(cycle,2),centroid_px=round(error,2),
                 iou=round(iou,3),epipolar=round(float(dd[1]),2),scale=round(scale,3),
                 measured_pixels=[[float(x),float(y)],[float(disparity_x),b]])
        return box,mate,dict(x=float(p[0]/SCALE),y=float(p[1]/SCALE)),log
