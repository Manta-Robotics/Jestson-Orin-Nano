"""Stereo Lab inference on the existing preview engine, owned by its GPU thread."""
import math, time
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import cv2
import numpy as np
from small_detector import detect_one, upright_eye
from manta_cuda import template_match
from manta_preview_xy import locate_frame
from manta_preview_pipeline import DEPTH_MAX_NS, XY_MAX_NS
from preview_rescue import PreviewRescue
from .tracking import Position, distance, MOVE_THRESHOLD
from .marked_vessel import match as match_markers

class LabPreview:
    def __init__(self, profile, scripts):
        self.rescue = PreviewRescue(profile/'main-optics.json', scripts.parent/'data/calibration/stereo-usb-1280x720.npz')
        with np.load(Path(__file__).with_name('vessel-templates.npz'), allow_pickle=False) as data:
            self.night_cabin, self.night_hull = data['cabin'], data['hull']
        self.workers = ThreadPoolExecutor(max_workers=1, thread_name_prefix='lab-depth')
        self.epoch = None
        self.detector = None

    def reset(self, epoch):
        self.epoch = epoch
        self.anchors = None
        self.near_scale = False
        self.marker_until = 0
        self.positions = [Position(k) for k in range(3)]
        self.last_seen = [0]*3

    def process(self, engine, epoch, k, stamp, pair, selector, project):
        if epoch[0] != 'manual' or stamp < epoch[2]:
            return 'expired', None
        if self.epoch != epoch:
            self.reset(epoch)
        if stamp <= self.last_seen[k] or not 0 <= time.time_ns()-stamp <= DEPTH_MAX_NS:
            return 'expired', None
        self.last_seen[k] = stamp
        if pair.shape != (720, 2560, 3):
            return 'error', None
        eyes = [upright_eye(pair[:, :1280]), upright_eye(pair[:, 1280:])]
        self.detector = engine
        try:
            a,b = self.detections(k, eyes, stamp, pair, selector, project)
        finally:
            self.detector = None
        if not self.compatible(k, a, b):
            return 'no_target', None

        if not 0 <= time.time_ns()-stamp <= DEPTH_MAX_NS:
            return 'expired', None
        # One pair, one depth calculation. Never infer depth from a predicted box.
        box = dict(xyxy=a['box'], confidence=a['score'])
        observed = b if selector.other else a
        info = dict(xyxy=observed['box'],confidence=observed['score'],tracking_state='candidate',
                    lab_xy=None,lab_source=observed.get('source'),
                    detection_eye='raw_R' if selector.other else 'raw_L')
        diag = {}
        q = a.get('marker_point')
        if q is None and k == 1:
            q = self.near_point(pair, a, b)
        if a.get('marker_point') is not None:
            diag.update(reason='measured', method='paired_marks')
        elif q:
            diag.update(reason='measured', method='patches')
            if observed.get('source') in ('center','full'):
                self.remember(eyes, [a,b], stamp)
        else:
            q = locate_frame(k, pair, box, self.rescue, stamp, diag, hull_fallback=(k==1), patch_fallback=(k==1))
        info.update(lab_method=diag.get('method'), lab_reason=diag.get('reason'))
        if not q or diag.get('reason') != 'measured':
            return 'candidate', info
        now = time.time_ns()
        if not 0 <= now - stamp <= XY_MAX_NS:
            return 'expired', None
        # Every input stamp has already passed capture_clock.wall_stamp.
        record = dict(stamp=str(stamp), sensor_clock=True, reason='measured', shared_range=diag.get('method')=='patch_range',
                      xy=[round(float(q[g]),4) for g in ('x','y')], age=(now-stamp)/1e6)
        fix = self.positions[k].update(record, now/1e9)
        if not fix['accepted'] or not fix['xy'] or fix['reason'] != 'measured':
            info['lab_reason'] = fix['reason']
            return 'candidate', info
        # Lab keeps its last screen point during a proposed move. Withhold it
        # until the current sample supports the displayed location.
        if distance(fix['sample'], fix['xy']) > MOVE_THRESHOLD:
            info['lab_reason'] = 'confirming_move'
            return 'candidate', info
        x,y = fix['xy']
        radius = math.hypot(x,y)
        if not .20 < radius <= 5.4:
            info['lab_reason'] = 'depth_range'
            return 'candidate', info
        info.update(tracking_state='observed', measured_box=tuple(a['box']),
                    lab_xy=dict(x=x, y=y, m=radius, deg=math.degrees(math.atan2(x,y)),
                                optical=q.get('optical')))
        return 'detected', info

    def detect(self,image):
        hit=detect_one(self.detector,image)
        if hit and hit['confidence']>=.60:
            return dict(score=hit['confidence'],box=hit['xyxy'],source='full',crop=False)

    def center_hit(self,image,width=800,contrast=False):
        # A second scale for near objects, using the same engine and threshold.
        left=(image.shape[1]-width)//2
        patch=image[:,left:left+width]
        if not contrast: patch=cv2.flip(patch,1)
        if width==640:
            patch=cv2.LUT(patch,np.round(255*(np.arange(256)/255)**(1.8 if contrast else 1.4)).astype(np.uint8))
        hit=detect_one(self.detector,patch)
        if not hit or hit['confidence']<.60:return None
        x,y,u,v=hit['xyxy']
        if min(x,width-u,y,720-v)<6 or u-x<145 or v-y<46:return None
        box=[left+x,y,left+u,v] if contrast else [left+width-u,y,left+width-x,v]
        return dict(score=hit['confidence'],box=box,source='center',crop=True)

    def compatible(self,k,a,b):
        if not a or not b or not a['box'] or not b['box']: return False
        x,y,u,v=a['box']
        l,t,r,h=b['box']
        if not (.65<(u-x)/(r-l)<1.55 and .60<(v-y)/(h-t)<1.67): return False
        if abs((y+v-t-h)*.5-(11.,-14.,-2.5)[k])>max(8.,.14*(v-y)): return False
        return abs(x+u-l-r)*.5<175

    # Dual-template tracking is restricted to the indoor main pair. Never learn
    # templates from predicted locations. Revalidate against the detector regularly.
    def remember(self,eyes,hits,stamp):
        tiles=[]
        for eye,hit in zip(eyes,hits):
            x,y,r,b=map(round,hit['box'])
            if min(x,y,1280-r,720-b)<12 or r-x<145 or b-y<46:return
            tile=cv2.cvtColor(eye[y:b,x:r],cv2.COLOR_BGR2GRAY)
            if tile.std()<12:return
            tiles.append((x,y,tile,hit['score']))
        self.anchors=(stamp,tiles)

    def track_pair(self,eyes,stamp):
        if not self.anchors or not 0<stamp-self.anchors[0]<4_000_000_000:return
        hits=[]
        for eye,(x,y,tile,score) in zip(eyes,self.anchors[1]):
            h,w=tile.shape
            x0=max(x-40,0)
            y0=max(y-26,0)
            area=cv2.cvtColor(eye[y0:y+h+26,x0:x+w+40],cv2.COLOR_BGR2GRAY)
            m=template_match(area,tile,cv2.TM_CCOEFF_NORMED)
            _,q,_,(dx,dy)=cv2.minMaxLoc(m)
            if not .94<=q<=1.001 or min(dx,dy,m.shape[1]-1-dx,m.shape[0]-1-dy)<1:return
            if cv2.absdiff(area[dy:dy+h,dx:dx+w],tile).mean()>18:return
            l,t=x0+dx,y0+dy
            hits.append(dict(score=score,box=[l,t,l+w,t+h],source='tracked',quality=q))
        if self.compatible(1,*hits):return hits

    def night_light(self,eyes):
        if self.night_hull is None or self.night_cabin is None:return
        hits=[]
        for i,eye in enumerate(eyes):
            image=cv2.cvtColor(cv2.resize(eye[:460],(640,230),interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2GRAY)
            image=cv2.GaussianBlur(image,(3,3),.8)
            template=cv2.GaussianBlur(self.night_hull[i],(3,3),.8)
            h,w=template.shape
            m=template_match(image,template,cv2.TM_CCOEFF_NORMED)
            _,q,_,(x,y)=cv2.minMaxLoc(m)
            if not .88<=q<=1 or min(x,y,m.shape[0]-y-1,m.shape[1]-x-1)<2:return
            gap=q-float(m[max(0,y-2):y+3,max(0,x-4):x+5].max())
            tile=image[y:y+h,x:x+w]
            master=cv2.GaussianBlur(self.night_cabin[i],(3,3),.8)
            sh,sw=master.shape
            v=float(template_match(tile[:sh,:sw],master,cv2.TM_CCOEFF_NORMED)[0,0])
            if gap<.025 or not .73<=v<=1 or tile.std()<5:return
            left,top=2*x-6,2*y+90
            hits.append(dict(score=min(v,q),box=[left,top,left+290,top+113],source='night_template',quality=q,gap=gap))
        return hits if len(hits)==2 and self.compatible(1,*hits) else None

    def detections(self,k,eyes,stamp,pair,selector,project):
        # One neural pass. The other box is supported by current stereo pixels.
        tracked=self.track_pair(eyes,stamp)
        j=int(selector.other)
        # Spend a retry on a *new* sample only. Recheck near targets at their scale.
        use_crop = bool((tracked and self.near_scale) or selector.misses == 1
                        or stamp < self.marker_until)
        hit=self.center_hit(eyes[j]) if use_crop else self.detect(eyes[j])
        selector.record('detected' if hit else 'no_target')
        if hit:
            self.near_scale=use_crop
            marked = match_markers(eyes, hit['box'], j) if k == 1 else None
            if marked:
                mate_box, point = marked
                mate = dict(score=hit['score'], box=mate_box, source='stereo')
                first, second = (mate, hit) if j else (hit, mate)
                first['marker_point'] = point
                self.anchors = None
                self.marker_until = stamp + 450_000_000 if use_crop else 0
                return first, second
            box=project(k,pair,hit['box'],hit['score'],from_right=selector.other)
            if box is not None:
                mate=dict(score=hit['score'],box=box,source='stereo')
                hits=[mate,hit] if j else [hit,mate]
                if tracked:
                    for old,new in zip(tracked,hits):
                        if old['quality']>=.975 and max(abs(a-b) for a,b in zip(old['box'],new['box']))<12:
                            new['box']=[.85*a+.15*b for a,b in zip(old['box'],new['box'])]
                return hits
        if tracked:
            return tracked
        # CPU-only dual templates still require fresh two-eye depth below.
        return self.night_light(eyes) or (None,None)

    def near_point(self,pair,a,b):
        # A large, nearly black hull can have a textureless center. Match
        # separated patches in the original pixels, using the Jetson geometry.
        import manta_preview_xy as mx
        from statistics import median
        x,y,u,v=a['box']
        l,t,r,h=b['box']
        w,ht=u-x,v-y
        cx,cy=(x+u)/2,(y+v)/2
        if w<145 or ht<46 or abs(cy-220)>65 or not self.compatible(1,a,b):return
        top=max(0,round(719-v)-72)
        gray=cv2.cvtColor(pair[top:round(719-y)+73],cv2.COLOR_BGR2GRAY)
        def feature(fx,fy):
            px,py=x+w*fx,y+ht*fy
            rx,ry=min(50,px-x,u-px),min(35,py-y,v-py)
            region=[px-rx,py-ry,px+rx,py+ry]
            m=mx.raw_measure(gray,top,region)
            if not m:return
            if not (l<=px-m['dx']<=r and t<=py-m['dy']<=h):return
            if abs((px-m['dx']-l)/(r-l)-fx)>.12:return
            valid=mx.base_match(1,dict(xyxy=region,confidence=a['score']),m)
            if not valid:return
            p=mx.predict(1,valid,mx.coeff[1],mx.bias[1])
            if p and np.isfinite(p['eye_m']):
                return (fx,p['eye_m'],float(px),float(py))
        results=[]
        for dx,dy in ((.10,.72),(.085,.63),(.16,.76),(.185,.66),(.20,.24),(.185,.76),(.16,.87)):
            # Independent CPU searches on the left and right of the same detection.
            left_future=self.workers.submit(feature,dx,dy)
            right=feature(1-dx,dy)
            results.extend(m for m in (left_future.result(),right) if m)
            if len(results)>=2 and min(m[0] for m in results)<.3 and max(m[0] for m in results)>.7:
                if max(m[1] for m in results)<=1.33*min(m[1] for m in results):break
        if len(results)<2:return
        dist=median(m[1] for m in results)
        support=[m for m in results if abs(m[1]-dist)<=max(.07,.20*dist)]
        if not support or len(support)*3<2*len(results):return
        # Require support in both halves of the hull, not just a single edge.
        left=[m[1] for m in support if m[0]<.5]
        right=[m[1] for m in support if m[0]>.5]
        if not left or not right:return
        if max(m[0] for m in support)-min(m[0] for m in support)<.4:return
        distance=(median(left)+median(right))*.5
        point=mx.locate(1,mx.bearing(1,cx,cy),distance)
        return point

