"""MANTA 01 marked indoor hull. Reuse the board geometry and 02 motion gates in local camera coordinates."""
import math
import cv2
import numpy as np
import manta_preview_xy as mx
import stereo_lab as lab
from small_detector import detect_one,upright_eye
from stereo_lab.dynamic02 import MotionLock,candidates,overlap
import manta_side_marks as side
RELEASE='zws20261227-201320'
spec=side.PROFILES[0]

def region(eye,rect):
    x,y,r,b=map(round,rect)
    if min(x,y,1280-r,720-b)<10 or r-x<15 or b-y<15:return
    p=side._stud(eye,rect,True)
    if p:return p
    patch=eye[y:b,x:r].astype(np.int16)
    d=patch[:,:,2]-np.maximum(patch[:,:,0],patch[:,:,1])
    n,labid,stats,centers=cv2.connectedComponentsWithStats(((d>13)&(patch[:,:,2]>40)).astype(np.uint8))
    hits=[]
    for (i,j,w,h,count),(u,v) in zip(stats[1:],centers[1:]):
        if min(i,j,r-x-i-w,b-y-j-h)<1 or not (8<=count<=220 and 3<=w<24 and 3<=h<19 and .35<=w/h<=3.5 and count>=.3*w*h):continue
        l,k=round(u),round(v)
        if not 8<=l<r-x-8 or not 8<=k<b-y-8:continue
        z=d[k-8:k+9,l-8:l+9]
        m=cv2.moments(np.maximum(0,z-10).astype(np.float32))
        if m['m00']>120 and z.max()>=24:hits.append((x+l-8+m['m10']/m['m00'],y+k-8+m['m01']/m['m00']))
    if len(hits)==1:return hits[0]

def reciprocal(eyes,pts):
    # A texture peak at the edge of the legacy 5 px search is ambiguous.
    # Require a closed correspondence and agreement with both colour centroids.
    offsets=[]
    for left,right in pts.transpose(1,0,2):
        pairs=[]
        for a,b,p,q in ((eyes[0],eyes[1],left,right),(eyes[1],eyes[0],right,left)):
            tile=cv2.cvtColor(cv2.getRectSubPix(a,(25,25),tuple(p)),cv2.COLOR_BGR2GRAY)
            area=cv2.cvtColor(cv2.getRectSubPix(b,(43,43),tuple(q)),cv2.COLOR_BGR2GRAY)
            if tile.std()<9 or area.std()<9:return
            scores=cv2.matchTemplate(area,tile,cv2.TM_CCOEFF_NORMED)
            _,score,_,(x,y)=cv2.minMaxLoc(scores)
            if min(x,y,18-x,18-y)<1 or score<.78:return
            pairs.append((x-9,y-9,score))
        if abs(pairs[0][0]-pairs[1][0])>7 or abs(pairs[0][0]+pairs[1][0])>3:return
        if abs(pairs[0][1]+pairs[1][1])>5 and min(z[2] for z in pairs)<.81:return
        offsets.append(right[0]-left[0]+.25*(pairs[0][0]-pairs[1][0]))
    x,y=pts[0].mean(axis=0)
    a=mx.bearing(0,x,y)
    u=(x-640)/640
    c0,c1,c2,_=mx.coeff[0]
    d=float(np.mean(offsets))
    if abs(d-(pts[1]-pts[0])[:,0].mean())>3.5:return
    g=.5*mx.BASE[0]*math.cos(a)/(mx.bearing(0,x+.25,y)-mx.bearing(0,x-.25,y))
    return dict(angle=a,disparity=d,inverse=(d-c0-c1*u-c2*u*u)/g,span=abs(mx.bearing(0,*pts[0,1])-mx.bearing(0,*pts[0,0])))

def marked_edge01(eyes,pts,g,diag):
    """Current two-eye target-only, outside 01's original single bearing.
    Cross-check all four studs against two independently extracted silhouettes.
    This is an estimate, not an extension of the original calibration.
    """
    az=g['angle']
    shift=min(abs(az-a) for a in spec['angles'])
    if not .125<shift<=.5 or abs(az)>.55 or g['inverse']<=0:return
    eye_range=float(np.interp(az,spec['angles'],spec['gains']))/g['inverse']
    local=(mx.BASE[0]/2+math.sin(az)*eye_range,math.cos(az)*eye_range)
    if not spec['min_m']<math.hypot(*local)<spec['max_m']:return
    if abs(math.hypot(*local)*g['span']/spec['span_m']-1)>.14:return
    gray=[cv2.cvtColor(im,cv2.COLOR_BGR2GRAY) for im in eyes]
    masks=[]
    for im,points in zip(gray,pts):
        x,y=points.mean(axis=0)
        span=points[1,0]-points[0,0]
        possible=[c for c in candidates(im,60) if .52<span/c[1]<.81
                  and abs(c[0][0]-x)<.13*c[1] and .04*c[2]<c[0][1]-y<.58*c[2]
                  and all(c[5][0]<pt[0]<c[5][2] and c[5][1]-12<pt[1]<c[5][3] for pt in points)]
        if len(possible)!=1:return
        masks.append(possible[0])
    a,b=masks
    iou=float(overlap(a[3],b[3]))
    if iou<.80 or not .78<a[4]/b[4]<1.27:return
    error=float(np.linalg.norm(b[0]-a[0]-(pts[1]-pts[0]).mean(axis=0)))
    if error>5 or abs(b[0][0]-a[0][0]-g['disparity'])>4:return
    diag.update(estimated=True,edge_marks=True,bearing_rad=round(az,5),iou=round(iou,3),
                mask_shift_error_px=round(error,2),original_angle_delta=round(shift,4))
    return local

def check01(eyes,box,j,diag):
    l,t,r,b=box
    w,h=r-l,b-t
    if not (130<w<325 and 44<h<190 and min(l,t,1280-r,720-b)>10):return
    points=[]
    for lo,hi in ((.01,.395),(.605,.99)):
        src=region(eyes[j],(l+lo*w-4,t-7,l+hi*w+4,t+.69*h))
        if src is None:return
        sign=1 if not j else -1
        x,y=src
        a,c=sorted([x+sign*spec[k] for k in ('min_px','max_px')])
        cy=y+sign*spec['dy']
        mate=region(eyes[1-j],(a,cy-20,c,cy+20))
        if not mate:return
        points.append((mate,src) if j else (src,mate))
    pts=np.array(points).transpose(1,0,2)
    shifts=pts[1]-pts[0]
    if np.max(abs(shifts[:,1]-spec['dy']))>8 or np.linalg.norm(shifts[0]-shifts[1])>.075*w:return
    if abs(shifts[0,1]-shifts[1,1])>4.5:return
    for eye,ps in zip(eyes,pts):
        dx,dy=ps[1]-ps[0]
        if not .43*w<dx<.82*w or abs(dy)>.38*dx:return
        x,y=ps.mean(axis=0)
        tile=cv2.getRectSubPix(eye,(int(w*.30),int(w*.105)),(x,y+.155*w))
        if np.median(tile)>90:return
    g=side.geometry(0,pts,eyes)
    if not g:
        g=reciprocal(eyes,pts)
        if g:diag['reciprocal']=True
    if not g:
        diag['reject']='no_texture'
        return
    local=side.local_xy(0,g,spec)
    if local is None:local=marked_edge01(eyes,pts,g,diag)
    if not local or not spec['min_m']<math.hypot(*local)<spec['max_m']:
        diag['reject']='outside_calibration'
        return
    span=g['span']*math.hypot(*local)
    if abs(span/spec['span_m']-1)>.16:return
    dx,dy=shifts.mean(axis=0)
    delta=np.array([dx,dy,dx,dy])
    left=np.asarray(box)-j*delta
    right=left+delta
    if min(right[0],right[1],1280-right[2],720-right[3])<5:return
    diag.update(markers=pts[0].tolist(),tilt_deg=round(math.degrees(math.atan2(*(pts[0,1]-pts[0,0])[::-1])),2),
                disparity=round(g['disparity'],3),span_m=round(span,4))
    return left.tolist(),right.tolist(),local

def proposals(net,eye,mode,prev):
    if mode=='crop':
        hit=side.crop_hit(net,eye,spec['crops'][0])
    elif mode=='roi':
        x,y=prev
        l=max(0,min(640,round(x)-320));t=max(0,min(80,round(y)-320))
        hit=detect_one(net,eye[t:t+640,l:l+640])
        if hit:hit['xyxy']=(np.array(hit['xyxy'])+[l,t,l,t]).tolist()
    else:
        if mode=='gamma':
            eye=cv2.LUT(eye,np.round(255*(np.arange(256)/255)**.74).astype(np.uint8))
        hit=detect_one(net,eye)
    if hit and .6<=hit['confidence']<=1:yield hit['xyxy'],hit['confidence']
    if mode=='full':
        for raw in getattr(net,'others',()):
            obj=detect_one(lambda x:raw,eye)
            if obj and obj['confidence']>=.60:yield obj['xyxy'],obj['confidence']

class PairTemplates01:
    """The same two live template searches as 02, with the side camera's vertical alignment."""
    remember=lab.LabPreview.remember
    track_pair=lab.LabPreview.track_pair
    anchors=None
    def compatible(self,k,a,b):
        return lab.LabPreview.compatible(self,0,a,b)

def find_marked01(eyes,previous,width):
    # Same short-range colour reacquisition as 02, with 01's opposite disparity.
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
            box=[cx-.5*w,cy-.20*w,cx+.5*w,cy+.44*w]
            diag={}
            hit=check01(eyes,box,0,diag)
            if not hit:continue
            if match:return
            match=hit,diag
    return match

class Dynamic01:
    def __init__(self):self.reset(None)
    def reset(self,ep):
        self.ep=ep
        self.last_stamp=0
        self.lock=MotionLock(0)
        self.reference=None
        self.physical_width=None
        self.last_support=0
        self.anchor=None
        self.mark_ref=None
        self.tiles=PairTemplates01()
        self.v=np.zeros(2)
        self.info={}
        self.success=0
    def learn(self,eyes,box,stamp,local):
        pos=np.reshape(box,(2,2)).mean(axis=0)
        if self.anchor:
            dt=(stamp-self.anchor[0])/1e9
            if .02<=dt<=.40:self.v=.5*self.v+.5*np.clip((pos-self.anchor[1])/dt,-550,550)
            else:self.v[:]=0
        self.anchor=(stamp,pos,np.array(box))
        self.success+=1
        if self.success>=3 and (self.reference is None or self.success%15==0):
            objects=candidates(cv2.cvtColor(eyes[0],cv2.COLOR_BGR2GRAY),60)
            hit=[q for q in objects if np.linalg.norm(q[0]-pos)<.24*(box[2]-box[0]) and .68<q[1]/(box[2]-box[0])<1.22]
            if len(hit)==1:
                self.reference=hit[0]
                (x,y),w=hit[0][:2]
                phi=mx.bearing(0,x+w/2,y)-mx.bearing(0,x-w/2,y)
                self.physical_width=math.hypot(*local)*phi
    @staticmethod
    def matches_detection(pair,boxes):
        # Keep only detections at this silhouette. Reject other identities.
        for j,box in boxes:
            l,t,r,b=box
            x,y,u,v=pair[j]
            area=max(0,min(r,u)-max(x,l))*max(0,min(b,v)-max(y,t))
            union=(r-l)*(b-t)+(u-x)*(v-y)-area
            if (union<=0 or area<.40*union or abs(l+r-x-u)>.32*(u-x)
                    or abs(t+b-y-v)>.90*(v-y)):
                return False
        return bool(boxes)
    def hull(self,eyes,returning=False):
        if not self.reference or self.physical_width is None:return
        gray=[cv2.cvtColor(im,cv2.COLOR_BGR2GRAY) for im in eyes]
        for level in (60,45,76):
            results=[]
            L,R=[candidates(g,level) for g in gray]
            for a in L:
                if not .51<a[4]/self.reference[4]<1.68 or overlap(a[3],self.reference[3])<.64:continue
                x,y=a[0]
                for b in R:
                    u,v=b[0]
                    if not (spec['min_px']<u-x<spec['max_px'] and abs(v-y-spec['dy'])<14 and .68<b[4]/a[4]<1.34):continue
                    iou=overlap(a[3],b[3])
                    if iou<.74 or overlap(b[3],self.reference[3])<.63:continue
                    rx=min(round(.49*a[1]),int(min(x,u,1280-u,1280-x))-18)
                    ry=min(round(.51*a[2]),int(min(y,v,720-y,720-v))-14)
                    if rx<45 or ry<26:continue
                    hit=mx.peak(*gray,x,y,rx,ry,dx=round(u-x),dy=round(v-y),wx=17,wy=13)
                    if not hit or math.dist(hit[:2],b[0])>9:continue
                    xx,yy,q,_=hit
                    rev=mx.peak(gray[1],gray[0],xx,yy,rx,ry,dx=round(x-u),dy=round(y-v),wx=17,wy=13)
                    if not rev:continue
                    quality=min(q,rev[2])
                    cycle=math.dist(rev[:2],a[0])
                    if returning:
                        # Require tighter shape, reprojection and template agreement on return.
                        if (iou<.85 or cycle>2.7 or math.dist(hit[:2],b[0])>5
                                or min(overlap(c[3],self.reference[3]) for c in (a,b))<.75):continue
                        if quality<(.78 if iou>=.90 else .81):continue
                    elif quality<.81 or cycle>3:continue
                    # Both masks and two opposite pixel searches must support this observation.
                    # The planar model is only calibrated near the centre. Outside it, report
                    # a separate short-range estimate checked against observed angular width.
                    az=mx.bearing(0,x,y)
                    if abs(az)>.56:continue
                    g=.5*mx.BASE[0]*math.cos(az)/(mx.bearing(0,x+.25,y)-mx.bearing(0,x-.25,y))
                    c0,c1,c2,_=mx.coeff[0];s=(x-640)/640
                    disparity=(.70*u+.30*xx)-x
                    inv=(disparity-c0-c1*s-c2*s*s)/g
                    if inv<=0:continue
                    width=mx.bearing(0,x+a[1]/2,y)-mx.bearing(0,x-a[1]/2,y)
                    if not .12<width<.44:continue
                    size_m=self.physical_width/width
                    stereo_m=float(np.interp(az,spec['angles'],spec['gains']))/inv
                    if abs(stereo_m-size_m)>.18*min(size_m,stereo_m) or not .60<stereo_m<1.28:continue
                    # Both estimates are measurements in this frame; no previous XY is published.
                    distance=.67*stereo_m+.33*size_m
                    loc=(mx.BASE[0]/2+distance*math.sin(az),distance*math.cos(az))
                    if not .65<math.hypot(*loc)<1.20:continue
                    extra=dict(disparity=round(disparity,3),stereo_m=round(stereo_m,3),
                               size_m=round(size_m,3),iou=round(float(iou),3),estimated=True)
                    results.append((a[5],b[5],loc,float(min(q,rev[2])),extra))
            if len(results)==1:return results[0]
            if len(results)>1:return
    def process(self,net,epoch,k,stamp,im,sel=None,project=None):
        if k!=0 or epoch[0]!='manual':
            self.reset(None)
            return 'paused',None
        if self.ep!=epoch or stamp-self.last_stamp>500000000:self.reset(epoch)
        info=self.info=dict(raw=False,paired=False,reject='no_mark_pair',scans=[])
        def age():return lab.time.time_ns()-stamp
        if stamp<=self.last_stamp or not 0<=age()<=350000000:return 'expired',None
        self.last_stamp=stamp
        if im.shape!=(720,2560,3):return 'error',None
        eyes=[cv2.rotate(e,cv2.ROTATE_180) for e in np.hsplit(im,2)]
        found=None
        recent=self.anchor and 0<stamp-self.anchor[0]<=500_000_000
        supported=self.anchor and 0<stamp-self.last_support<=1_000_000_000 and stamp-self.anchor[0]<20_000_000_000
        pos=None
        if recent:pos=self.anchor[1]+self.v*((stamp-self.anchor[0])/1e9)
        boxes=[]
        def scan(modes):
            for mode,j in modes:
                if age()>265000000:break
                info['scans'].append(mode+str(j))
                for box,score in proposals(net,eyes[j],mode,pos):
                    boxes.append((j,box))
                    info.update(raw=True,score=score,eye='LR'[j],source=mode)
                    info['mate' if j else 'box']=box
                    diag={}
                    hit=check01(eyes,box,j,diag)
                    if hit:
                        info.update(diag,method='reciprocal_marks' if diag.get('reciprocal') else 'side_paired_marks')
                        return hit
                    if diag.get('reject'):info['reject']=diag['reject']
        # 01's audited field of view benefits from its native mirrored crop.
        # The other eye gets a full-frame neural pass on failure.
        found=scan([('crop',0),('full',1)])
        if not found and recent and age()<300000000 and self.tiles.anchors:
            hits=self.tiles.track_pair(eyes,stamp)
            if hits:
                diag={}
                hit=check01(eyes,hits[0]['box'],0,diag)
                if hit and max(abs(x-y) for x,y in zip(hits[1]['box'],hit[1]))<=10:
                    found=hit
                    info.update(diag,source='two_eye_track',method='tracked_marks',score=min(h['quality'] for h in hits))
        if not found and self.mark_ref and 0<stamp-self.mark_ref[0]<=500_000_000 and 0<stamp-self.anchor[0]<=1_000_000_000 and age()<295000000:
            hit=find_marked01(eyes,*self.mark_ref[1:])
            if hit:
                found,diag=hit
                info.update(diag,source='color_reacquire',method='color_marks',score=0.)
        if not found and recent and age()<300000000:
            for centre in (pos,self.anchor[1]):
                box=self.anchor[2]+np.tile(centre-self.anchor[1],2)
                diag={}
                found=check01(eyes,box,0,diag)
                if found:
                    info.update(diag,source='marker_reacquire',method='side_reacquire',score=0.)
                    break
        if not found and supported and age()<305000000:
            h=self.hull(eyes)
            if h and self.tiles.compatible(0,{'box':h[0]},{'box':h[1]}):
                found=h[:3]
                info.update(source='stereo_hull',method='stereo_hull',score=h[3],primary_reject=info.get('reject'),**h[4])
        if not found:
            modes=[('roi',0)] if recent else []
            found=scan(modes+[('full',0),('crop',1),('gamma',0)])
        if (not found and not supported and self.anchor and self.last_support
                and 1_000_000_000<stamp-self.last_support and 0<stamp-self.anchor[0]<20_000_000_000
                and age()<300000000):
            # A recent marked hull supplies shape and width only. The old XY is never reused.
            # Without YOLO this frame may only prime an empty lock and can never publish.
            h=self.hull(eyes,returning=True)
            if h and self.tiles.compatible(0,{'box':h[0]},{'box':h[1]}):
                identified=self.matches_detection(h,boxes)
                if identified or (not boxes and self.lock.pending is None):
                    found=h[:3]
                    info.update(source='hull_reacquire' if identified else 'hull_pending',
                                method='stereo_hull',score=h[3],primary_reject=info.get('reject'),**h[4])
        if not found:
            if not info['raw']:info['reject']='no_detection'
            return 'no_target',None
        if not 0<=age()<=350000000:return 'expired',None
        a,b,p=found
        info.update(paired=True,box=a,mate=b,reject=None)
        self.lock.ray=np.array([mx.bearing(0,*np.reshape(box,(2,2)).mean(axis=0)) for box in (a,b)])
        now=lab.time.time_ns()
        state=self.lock.update(dict(xy=p,stamp=stamp,sensor_clock=True,reason='measured',age=(now-stamp)/1e6,shared_range=True),now/1e9)
        if info.get('source')=='hull_pending':
            return 'candidate',dict(lab_reason='acquiring')
        if not state['accepted']:return 'candidate',dict(lab_reason=state['reason'])
        self.last_support=stamp
        if info.get('edge_marks'):info['mark_path']=info['method']
        if info['method'] in ('side_paired_marks','reciprocal_marks'):
            self.learn(eyes,a,stamp,p)
            self.tiles.anchors=None
            self.tiles.remember(eyes,[dict(box=box,score=info['score']) for box in (a,b)],stamp)
        if info['method'] in ('side_paired_marks','reciprocal_marks','color_marks'):
            self.mark_ref=(stamp,np.reshape(a,(2,2)).mean(axis=0),a[2]-a[0])
        if info.get('edge_marks'):info['method']='edge_marks'
        x,y=mx.rotate(0,*p)
        xy=dict(x=round(x,3),y=round(y,3),m=math.hypot(x,y),deg=math.degrees(math.atan2(x,y)),
                estimated=info.get('estimated',False),local_range_m=math.hypot(*p),local_xy=list(p),optical=None)
        return 'detected',dict(xyxy=a,measured_box=a,confidence=info.get('score'),tracking_state='observed',
                     lab_xy=xy,lab_method=info['method'],lab_reason='measured',detection_eye='raw_L')

