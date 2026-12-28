import cv2,math,json,time
from rig_geometry import optical_sample
from pathlib import Path
import numpy as np
from statistics import median
c=cv2
params=json.loads(Path(__file__).with_suffix('.json').read_bytes())
coeff=params['full']
bias=params['angle_bias_deg']['full']
def peak(A,B,x,y,rx,ry,dx=0,dy=0,wx=175,wy=40):
    x=int(round(x)); y=int(round(y))
    sx=max(x+dx-wx,rx);ex=min(x+dx+wx,B.shape[1]-1-rx)
    sy=max(y+dy-wy,ry);ey=min(y+dy+wy,len(B)-1-ry)
    if min(x-rx,y-ry,A.shape[1]-x-rx-1,len(A)-y-ry-1)<0 or sx+3>ex or sy+3>ey:return
    a=A[y-ry:y+ry+1,x-rx:x+rx+1]
    b=B[sy-ry:ey+ry+1,sx-rx:ex+rx+1]
    if np.ptp(a)<12:return
    M=c.matchTemplate(b,a,c.TM_CCOEFF_NORMED);_,q,_,(i,j)=c.minMaxLoc(M)
    if not 0<i<ex-sx or not 0<j<ey-sy:return
    def sub(a,b):return float(.5*(b-a)/max(1e-6,2*q-a-b))
    u=sx+i+sub(M[j,i-1],M[j,i+1]);v=sy+j+sub(M[j-1,i],M[j+1,i])
    M[max(0,j-4):j+5,max(0,i-5):i+6]=-1
    return u,v,q,float(q-M.max())
def measure(pair,top,box):
    a,b=np.hsplit(pair,2)
    x1,y1,x2,y2=box; w=x2-x1;h=y2-y1
    x=round(1279-(x1+x2)/2);y=round(719-(y1+y2)/2)-top
    rx=min(66,round(.42*w));ry=min(40,round(.42*h))
    if rx<7 or ry<5:return
    m=peak(a,b,x,y,rx,ry)
    if not m:return
    u,v,q,margin=m
    rev=peak(b,a,u,v,rx,ry)
    if not rev:return
    err=math.hypot(rev[0]-x,rev[1]-y)
    dx=round(u-x);dy=round(v-y)
    roi=a[y-ry:y+ry+1,x-rx:x+rx+1]
    features=c.goodFeaturesToTrack(roi,60,.001,4,blockSize=4)
    if features is None:return
    P=features[:,0]+np.float32([x-rx,y-ry])
    rr=max(5,min(13,round(h*.27)))
    kw=dict(winSize=(2*rr+1,2*rr+1),maxLevel=0,criteria=(3,22,.01),flags=c.OPTFLOW_USE_INITIAL_FLOW,minEigThreshold=.0001)
    t,s,cost=c.calcOpticalFlowPyrLK(a,b,P,P+np.float32([dx,dy]),**kw)
    back,z,rcost=c.calcOpticalFlowPyrLK(b,a,t,P.copy(),**kw)
    ok=(s[:,0]>0)&(z[:,0]>0)&(cost[:,0]<13)&(rcost[:,0]<13)&(np.linalg.norm(P-back,axis=1)<.70)&(np.abs(t-P-[dx,dy])<[4.,2.6]).all(1)
    pts=[]
    for (l,j),(r,k) in zip(P[ok],t[ok]):
        if min(l,r,1280-l,1280-r,j,k,len(a)-j,len(a)-k)<rr+1:continue
        one=c.getRectSubPix(a,kw['winSize'],(float(l),float(j)))
        two=c.getRectSubPix(b,kw['winSize'],(float(r),float(k)))
        score=float(c.matchTemplate(one,two,c.TM_CCOEFF_NORMED)[0,0])
        if score>=.82 and np.ptp(one)>=16:pts.append([float(l),float(j+top),float(r),float(k+top),score])
    return dict(dx=u-x,dy=v-y,score=q,margin=margin,back=err,reverse=rev[2],rev_margin=rev[3],pts=np.round(pts,4).tolist())

raw_measure=measure
MOUNTS=tuple(map(tuple,params['mounts']))
BASE=tuple(params['baseline_m'])
def rotate(k,x,y):
    a,b,deg=MOUNTS[k];s=math.sin(math.radians(deg));c=math.cos(math.radians(deg))
    return a+c*x+s*y,b-s*x+c*y
def origin_dir(k,ang):
    # First raw eye is on the starboard side of the inverted rig.
    x0,y0=rotate(k,BASE[k]/2,0)
    theta=math.radians(MOUNTS[k][2])+ang
    return x0,y0,math.sin(theta),math.cos(theta)
def local_range(k,ang,r):
    x,y,u,v=origin_dir(k,ang)
    p=x*u+y*v
    q=r*r-(x*x+y*y-p*p)
    return math.sqrt(q)-p if q>0 else None
def locate(k,ang,d):
    if d is None or not math.isfinite(d) or d<=0:return None
    x,y,u,v=origin_dir(k,ang)
    x+=u*d;y+=v*d
    return dict(x=x,y=y,m=math.hypot(x,y),deg=math.degrees(math.atan2(x,y)),eye_m=d)
def bearing(k,cx,cy):
    # Angular lens approximation near the waterline. The original pinhole
    # inverse has a fold on the wide-angle edge. Keep a monotone extension.
    main=k==1
    C=634.548 if main else 656.768
    f=602.218 if main else 680.092
    u=(cx-C)/f
    v=(cy-(227.94 if main else 343.16))/f
    r=math.hypot(u,v)
    if main:
        # Low-order angular expansion of the original rectilinear distortion.
        a=.16;b=.08
    else:
        a=.28667;b=.174
    if r==0:return 0.
    theta=r*(1+a*r*r+b*r**4)
    pitch=-.12508 if main else 0.
    return math.atan2(u*math.sin(theta)/r,math.cos(theta)*math.cos(pitch)-v*math.sin(theta)/r*math.sin(pitch))
def base_match(k,box,m):
    if not box or not m or k not in (0,1,2):return None
    if not all(math.isfinite(float(m[v])) for v in ('dx','dy','score','reverse','margin','rev_margin','back')):return
    if not (0.60 <= box.get('confidence',0) <= 1 and len(box.get('xyxy',()))==4):return
    x,y,x2,y2=box['xyxy']
    if not (0.6<=box['confidence']<=1 and 2<=x<x2<=1277 and 2<=y<y2<=717 and x2-x>=22 and y2-y>=14):return
    if (min(m['score'],m['reverse'])<.78 or min(m['margin'],m['rev_margin'])<.025 or m['back']>1.85):return
    cx,cy=(x+x2)/2,(y+y2)/2
    # Coarse vertical consistency of the original non-rectified eye pair.
    if abs(m['dy']-(11.,-14.,-2.5)[k])>3.5:return
    if abs(cy-(220 if k==1 else 360))>65:return
    d0=[a-c for a,b,c,e,q in m['pts']]
    d=-m['dx']
    if len(d0)>=5:
        md=median(d0)
        if abs(md-d)>2.2 or median(abs(q-md) for q in d0)>1.9:return
        d=.55*d+.45*md
    else:
        if m['score']<.84 or m['margin']<.06 or m['back']>1.1:return
    theta=bearing(k,cx,cy)
    if abs(theta)>math.radians(73):return
    # Pixel disparity for a target one metre from the first optical center.
    h=.5/(bearing(k,cx+.25,cy)-bearing(k,cx-.25,cy))
    g=h*BASE[k]*math.cos(theta)
    return dict(u=(cx-640.)/640.,v=(cy-([360.,220.,360.][k]))/100.,d=d,g=g,angle=theta,n=len(d0),score=m['score'])

def combine_matches(k,box,m,hit):
    """Fuse disparities in raw pixels. hit = StereoRescue.measure output for this pair."""
    first=base_match(k,box,m)
    if not hit or not box or len(hit.get('points',[]))<5:
        return dict(first,source='template') if first else None
    # Use the accepted left/right pairs, not the pre-calibration distance.
    pts=hit['points']
    ds=[l-r for l,t,r,b in pts]
    d=median(ds)
    dy=median(b-t for l,t,r,b in pts)
    if (not math.isfinite(d+dy) or abs(dy-(11.,-14.,-2.5)[k])>3.5
            or median(abs(z-d) for z in ds)>1.9):
        return dict(first,source='template') if first else None
    if first:
        if abs(first['d']-d)>2.2:return None
        return dict(first,source='joint',d=.5*(first['d']+d))
    x,y,r,b=box['xyxy']
    cx,cy=(x+r)/2,(y+b)/2
    theta=bearing(k,cx,cy)
    if abs(theta)>math.radians(73) or abs(cy-(220 if k==1 else 360))>65:return None
    h=.5/(bearing(k,cx+.25,cy)-bearing(k,cx-.25,cy))
    return dict(u=(cx-640.)/640.,v=(cy-(220. if k==1 else 360.))/100.,
                d=d,g=h*BASE[k]*math.cos(theta),angle=theta,n=len(pts),
                score=hit['score'],source='rescue')

def predict(k,m,p,bias=0.):
    if not m:return
    u=m['u']
    zero=p[0]+p[1]*u+p[2]*u*u
    denom=m['d']-zero
    if not math.isfinite(denom) or denom<=0:return
    dist=m['g']*p[3]/denom
    if not .45<=dist<=6.5:return
    # Correct side rays only in the inward-looking overlap, taper the edges.
    a=m['angle']
    inward=math.degrees(a)*(1-k)
    weight=max(0.,min(1.,(inward+5)/15,(73-inward)/10)) if k!=1 else 0.
    return locate(k,a+math.radians(bias*weight),dist)


def near02(gray, top, box):
    """Short-range 02 hull. No colour, held positions, template history or radio input."""
    x0,y0,x1,y1=box['xyxy']
    w,h=x1-x0,y1-y0
    cx,cy=(x0+x1)/2,(y0+y1)/2
    if not (.60<=box['confidence']<=1 and 145<=w<=300 and 46<=h<=155 and
            abs(cx-640)<285 and abs(cy-220)<=65 and min(x0,y0,1279-x1,719-y1)>=12):
        return
    a,b=np.hsplit(gray,2)
    votes=[[],[]]
    # Separate votes from both flanks. Only current monochrome pixels.
    for side,fxs in enumerate(((.055,.125,.195),(.805,.875,.945))):
        for fy in (.32,.42,.52,.62,.72):
            for fx in fxs:
                x,y=round(1279-x0-fx*w),round(719-y0-fy*h)-top
                hit=peak(a,b,x,y,21,14,dy=-17,wy=7)
                if not hit:continue
                l,t,q,margin=hit
                if q<.84 or margin<.06 or abs(t-y+16.91)>2.2:continue
                check=peak(b,a,l,t,21,14,dy=17,wy=7)
                if (not check or check[2]<.84 or check[3]<.06 or math.hypot(check[0]-x,check[1]-y)>1.1):continue
                px,py=1279-x,719-y-top
                d=x-l
                theta=bearing(1,px,py)
                g=.5*BASE[1]*math.cos(theta)/(bearing(1,px+.25,py)-bearing(1,px-.25,py))
                pt=predict(1,dict(d=d,g=g,angle=theta,u=(px-640)/640),coeff[1])
                if pt and .55<=pt['eye_m']<=1.12:
                    votes[side].append((pt['y'],fx,fy))
    fwd=[];support=0
    for group in votes:
        if len(group)<3:return
        z=median(v[0] for v in group)
        good=[v for v in group if abs(v[0]-z)<.026]
        if (len(good)<3 or len(good)*3<2*len(group) or
            len({v[2] for v in good})<2 or len({v[1] for v in good})<2):return
        fwd.append(median(v[0] for v in good))
        support+=len(good)
    if abs(fwd[0]-fwd[1])>.055:return
    theta=bearing(1,cx,cy)
    z=.5*sum(fwd)
    width=z*(math.tan(bearing(1,x1,cy))-math.tan(bearing(1,x0,cy)))
    # Scale fitted on seven 0.76 m pairs for these hull patches only.
    # Centre of camera 02 is the reference. Do not apply the red-stud gain.
    t=locate(1,theta,z/math.cos(theta))
    scale=0.940531575
    if not t or not .62<=t['m']*scale<=.92 or not .26<=width<=.32:return
    return dict(method='near02',support=support,width_m=width*scale,
                xy=[float(t['x']*scale),float(t['y']*scale)],eye_m=float(t['eye_m']*scale))



def hull02(gray, top, box):
    """Fallback for one current 02 detection. No state, history or range extrapolation."""
    x0, y0, x1, y1 = box['xyxy']
    w, h = x1-x0, y1-y0
    cx, cy = (x0+x1)/2, (y0+y1)/2
    if not (2 <= x0 < x1 <= 1277 and 2 <= y0 < y1 <= 717 and w>=44 and h>=24
            and abs(cy-220)<=65 and .60 <= box['confidence'] <= 1):
        return None
    a,b = np.hsplit(gray,2)
    rx,ry = min(16, int(.135*w)), min(11, int(.19*h))
    theta = bearing(1,cx,cy)
    if abs(theta)>math.radians(73):
        return None
    u = (cx-640)/640
    c0,c1,c2,_ = coeff[1]
    zero = c0+c1*u+c2*u*u
    g = .5*BASE[1]*math.cos(theta)/(bearing(1,cx+.25,cy)-bearing(1,cx-.25,cy))
    votes = []
    for fy in (.48,.64,.78):
        for fx in (.15,.30,.50,.70,.85):
            x,y = round(1279-x0-fx*w), round(719-y0-fy*h)-top
            hit = peak(a,b,x,y,rx,ry,dy=-14,wy=7)
            if not hit:
                continue
            l,t,q,margin = hit
            if q<.84 or margin<.06 or abs(t-y+14)>3.5:
                continue
            check = peak(b,a,l,t,rx,ry,dy=14,wy=7)
            if (not check or check[2]<.84 or check[3]<.06
                    or math.hypot(check[0]-x,check[1]-y)>1.1):
                continue
            d = x-l
            votes.append((d,fx,fy,t-y))
    if len(votes)<3:
        return None
    d = median(v[0] for v in votes)
    dy = median(v[3] for v in votes)
    good = [v for v in votes if abs(v[0]-d)<=min(1.9,.12*(d-zero)) and abs(v[3]-dy)<=1.25]
    if (len(good)<3 or len(good)*3<2*len(votes) or len({v[2] for v in good})<2
            or max(v[1] for v in good)-min(v[1] for v in good)<.4):
        return None
    d = median(v[0] for v in good)
    m = dict(d=d,angle=theta,u=u,g=g,n=len(good))
    point = predict(1,m,coeff[1])
    if not point:
        return None
    return point, m


def night_hull03(gray, top, box, diagnostic,*,deadline_ns=None):
    """Wide overlapping strips recover the dark hull at small angular sizes.
    Search past the physical bounds so beyond-range peaks cannot vote in range.
    """
    l,t,r,b = box['xyxy']
    w,h = r-l,b-t
    cx,cy = (l+r)/2,(t+b)/2
    a,other = np.hsplit(cv2.GaussianBlur(cv2.convertScaleAbs(np.minimum(gray,32),alpha=255/32),
                                           (5,5),1.1),2)
    rx,ry = round(w*.44),round(h*.14)
    votes = []
    for fy in (.46,.51,.56,.61,.66,.71):
        if deadline_ns is not None and time.monotonic_ns() >= deadline_ns:
            return
        for fx in (.23,.32,.41,.50,.59,.68,.77):
            x,y = round(1279-l-w*fx),round(719-t-h*fy)-top
            hit = peak(a,other,x,y,rx,ry,dx=-40,dy=-2,wx=57,wy=8)
            if not hit:
                continue
            xx,yy,q,margin = hit
            if q < .78 or margin < .025 or abs(yy-y+2.5)>3.5:
                continue
            rev = peak(other,a,xx,yy,rx,ry,dx=40,dy=2,wx=57,wy=8)
            if (rev and rev[2]>=.78 and rev[3]>=.025
                    and math.hypot(rev[0]-x,rev[1]-y)<=1.85):
                votes.append((x-xx,yy-y,fx,fy))
    if len(votes)<16:
        return
    def cluster(seed):
        return [p for p in votes if abs(p[0]-seed[0])<=1.8 and abs(p[1]-seed[1])<=1.7]
    group = max(map(cluster,votes),key=len)
    span = max(v[2] for v in group)-min(v[2] for v in group)
    rows = len({v[3] for v in group})
    if len(group)<16 or len(group)*3<2*len(votes) or rows<4 or span<.36:
        return
    d = median(v[0] for v in group)
    if median(abs(v[0]-d) for v in group)>.95:
        return
    theta = bearing(2,cx,cy)
    g = .5*BASE[2]*math.cos(theta)/(bearing(2,cx+.25,cy)-bearing(2,cx-.25,cy))
    point = predict(2,dict(d=d,g=g,angle=theta,u=(cx-640)/640),coeff[2],bias[2])
    if not point and diagnostic is not None:
        u = (cx-640)/640
        a0,a1,a2,scale = coeff[2]
        disparity = d-(a0+a1*u+a2*u*u)
        diagnostic['patch_reason'] = 'depth_range' if disparity>0 else 'nonpositive_disparity'
        diagnostic['patch_corrected_px'] = float(disparity)
        diagnostic['patch_gain'] = float(g*scale)
    if point:
        return point,dict(support=len(group),votes=len(votes),rows=rows,span=round(span,3),wide=True)


def patch_range(k, gray, top, box, diagnostic=None, *, deadline_ns=None):
    """Triangulate a single exposure using spatially distributed hull texture."""
    if k not in (0, 1, 2) or not .60 <= box['confidence'] <= 1:
        return
    l, t, r, b = box['xyxy']
    w, h = r-l, b-t
    cx, cy = (r+l)/2, (t+b)/2
    # On 02 a large nearby hull can straddle the lower edge of the
    # waterline band. Keep the original centre gate for other detections.
    lower_main = (k == 1 and 285 < cy <= 305 and t <= 285
                  and 145 <= w <= 300 and 46 <= h <= 155 and abs(cx-640) < 285)
    # Side waterlines are centred at y=360, not the main camera's y=220.
    # Only a large box overlapping the original band may straddle its edge.
    side_edge = (k in (0,2) and 65 < abs(cy-360) <= 85 and t <= 425 and b >= 295
                 and 145 <= w <= 300 and 46 <= h <= 155 and abs(cx-640) < 285)
    if not (2 <= l < r <= 1277 and 2 <= t < b <= 717
            and w >= (44 if k == 1 else 64) and h >= (24 if k == 1 else 45)
            and (abs(cy-(220 if k == 1 else 360)) <= 65 or lower_main or side_edge)):
        return
    theta = bearing(k, cx, cy)
    if abs(theta) > math.radians(73):
        return
    a, other = np.hsplit(gray,2)
    roi = np.s_[round(719-b)-top:round(719-t)-top, round(1279-r):round(1279-l)]
    if np.array_equal(a[roi], other[roi]):
        return
    dark = k == 2 and np.median(a[roi]) < 48
    if k == 2 and w < 120 and dark:
        check = {} if diagnostic is None else diagnostic
        primary = night_hull03(gray,top,box,check,deadline_ns=deadline_ns)
        if primary or check.get('patch_reason') or w < 90:
            return primary
    else:
        if k == 2 and w < 100:
            return
        pixels = gray
        if dark:
            cap = max(48,min(72,round(np.percentile(a[roi],90))))
            pixels = cv2.convertScaleAbs(np.minimum(gray,cap),alpha=255/cap)
        primary = _grid_range(k,pixels,top,box,theta,lower_main or side_edge or k == 0,deadline_ns=deadline_ns)
        if primary or not dark:
            return primary
        if w > 180:
            if w > 300 or h > 155:
                return
            # A large dark hull may have a featureless centre. Check both flanks.
            pixels = cv2.convertScaleAbs(np.minimum(gray,64),alpha=255/64)
            match = _grid_range(k,pixels,top,box,theta,True,outline='flanks',deadline_ns=deadline_ns)
            if match or k != 2 or abs(cx-640) < 300:
                return match
            # Off-axis hulls near bright reflections. Thin horizontal
            # patches isolate the deck. Require both flanks and agreement
            # under two intensity mappings of this same stereo exposure.
            dim = cv2.convertScaleAbs(np.minimum(gray,24),alpha=255/24)
            lit = cv2.convertScaleAbs(np.minimum(gray,80),alpha=255/80)
            for outline in ('rail','flanks'):
                first = _grid_range(k,dim,top,box,theta,True,outline=outline,deadline_ns=deadline_ns)
                if first:
                    second = _grid_range(k,lit,top,box,theta,True,outline=outline,deadline_ns=deadline_ns)
                    if second and abs(first[0]['eye_m']/second[0]['eye_m']-1) <= .06:
                        return first
            # Clip water glare only after both ordinary passes failed.
            # Recheck at a different contrast and window size. A rejected
            # positive range never reaches this path in locate_frame.
            if np.percentile(a[roi],25) <= 12:
                return _shadow_grid03(gray,top,box,theta,deadline_ns)
            return

    # A second scale for dim 03 hulls only. Extend the peak search beyond
    # the valid disparity band so an out-of-range peak cannot vote in range.
    cap = 48 if w < 120 else 64
    pixels = cv2.convertScaleAbs(np.minimum(gray,cap),alpha=255/cap)
    secondary = _grid_range(2,pixels,top,box,theta,side_edge,second_scale=True,deadline_ns=deadline_ns)
    if secondary or w < 120 or h > 155:
        return secondary

    # Try smaller windows across the deck when the broad patches include
    # reflections. Retain the same bidirectional and spatial checks.
    deck = _grid_range(2,pixels,top,box,theta,side_edge,outline='deck',deadline_ns=deadline_ns)
    if deck:
        return deck
    pixels = cv2.convertScaleAbs(np.minimum(gray,96),alpha=255/96)
    return _grid_range(2,pixels,top,box,theta,side_edge,outline='upper',deadline_ns=deadline_ns)


def _shadow_grid03(gray,top,box,theta,deadline_ns):
    def probe(cap,outline):
        if deadline_ns is not None and time.monotonic_ns()+5_000_000 >= deadline_ns:
            return
        lut=np.clip(np.arange(256)*255./cap,0,255).round().astype(np.uint8)
        return _grid_range(2,cv2.LUT(gray,lut),top,box,theta,True,
                           outline=outline,deadline_ns=deadline_ns)
    primary=probe(12,'shadow')
    if primary:
        for cap in (9,15):
            check=probe(cap,'shadow_check')
            if check and abs(primary[0]['eye_m']/check[0]['eye_m']-1)<=.06:
                if deadline_ns is None or time.monotonic_ns()<deadline_ns:
                    return primary


def _grid_range(k,gray,top,box,theta,both_sides,second_scale=False,outline=None,*,deadline_ns=None):
    l,t,r,b = box['xyxy']
    w,h = r-l,b-t
    a, other = np.hsplit(cv2.GaussianBlur(gray,(5,5),1.1),2)
    c0, c1, c2, scale = coeff[k]
    # Expected vertical displacement in the inverted, unrectified pair.
    offset = (11.,-16.9,-2.5)[k]
    dy = round(offset)
    rx, ry = min(23,round(w*.15)), min(16,round(h*.21))
    if second_scale:
        rx,ry = (38,14) if w < 120 else (28,15)
    rows_y = (.22,.33,.43,.55,.68,.80)
    cols_x = (.09,.17,.26,.34,.42,.50,.58,.66,.74,.83,.91)
    if outline in ('flanks','rail'):
        rx,ry = (22,5) if outline == 'rail' else (19,8)
        cols_x = (.09,.12,.15,.19,.23,.50,.77,.81,.85,.88,.91)
        rows_y = (.44,.51,.58,.65,.72,.79)
    elif outline in ('shadow','shadow_check'):
        rx,ry=(28,13) if outline=='shadow' else (30,12)
        cols_x=(.09,.12,.16,.22,.29,.50,.71,.78,.84,.88,.91)
        rows_y=(.37,.44,.51,.58,.65,.72)
    elif outline:
        rx,ry = 17,11
        rows_y = ((.27,.38,.49,.60,.71,.82) if outline == 'deck'
                  else (.15,.26,.37,.48,.59,.70))
        cols_x = tuple(.08+.082*i for i in range(11))
    votes = []
    for fy in rows_y:
        if deadline_ns is not None and time.monotonic_ns() >= deadline_ns:
            return
        for fx in cols_x:
            x, y = round(1279-l-w*fx), round(719-t-h*fy)-top
            # Lens correction is local to this patch, in full upright coordinates.
            px, py = 1279-x, 719-y-top
            angle = bearing(k, px, py)
            if abs(angle) > math.radians(73):
                continue
            u = (px-640)/640
            zero = c0 + c1*u + c2*u*u
            slope = bearing(k,px+.25,py)-bearing(k,px-.25,py)
            if slope <= 0:
                continue
            g = .5*BASE[k]*scale*math.cos(angle)/slope
            lo, hi = math.floor(zero+g/6.5)-2, math.ceil(zero+g/.45)+2
            if second_scale or outline:
                lo,hi = min(-12,lo),max(95,hi)
            dx, wx = round((lo+hi)/2), math.ceil((hi-lo)/2)
            hit = peak(a,other,x,y,rx,ry,dx=-dx,dy=dy,wx=wx,wy=7)
            if not hit:
                continue
            xx, yy, score, margin = hit
            d = x-xx-zero
            if not (score >= .78 and margin >= .025 and d > 0
                    and .45 <= g/d <= 6.5 and abs(yy-y-offset) <= 3.5):
                continue
            rev = peak(other,a,xx,yy,rx,ry,dx=dx,dy=-dy,wx=wx,wy=7)
            if (rev and rev[2] >= .78 and rev[3] >= .025
                    and math.hypot(rev[0]-x,rev[1]-y) <= 1.85):
                votes.append((g/d, yy-y, fx, fy))
    if len(votes) < 8:
        return

    def cluster(seed):
        return [p for p in votes if abs(seed[0]/p[0]-1) < .145 and abs(p[1]-seed[1]) <= 1.7]
    group = max(map(cluster,votes), key=len)
    rows = len({p[3] for p in group})
    span = max(p[2] for p in group)-min(p[2] for p in group)
    if len(group) < 8 or 5*len(group) < 3*len(votes) or rows < 3 or span < .30:
        return
    if (second_scale or outline) and (len(group) < 10 or span < .4):
        return
    if both_sides and not (min(p[2] for p in group) <= .26 and max(p[2] for p in group) >= .74):
        return
    dist = median(p[0] for p in group)
    inward = math.degrees(theta)*(1-k)
    weight = max(0.,min(1.,(inward+5)/15,(73-inward)/10)) if k != 1 else 0.
    point = locate(k, theta+math.radians(bias[k]*weight), dist)
    return point, dict(support=len(group), votes=len(votes), rows=rows, span=round(span,3),wide=False)


def locate_frame(k,pair,box,rescue,stamp,diagnostic=None,*,hull_fallback=False,patch_fallback=False):
    b=box['xyxy']
    top=max(0,round(719-b[3])-72)
    stop=round(719-b[1])+73
    gray=cv2.cvtColor(pair[top:stop],cv2.COLOR_BGR2GRAY)
    corr=raw_measure(gray,top,b)
    old=rescue.cache[k]
    # 辅助匹配器不可用时，主匹配仍需通过原有的模板、反向和几何校验。
    alt=old[1] if old and old[0][1]==stamp and tuple(b)==old[0][2] else (
        rescue.matcher.measure(k,pair,b) if rescue.matcher is not None else None)
    m=combine_matches(k,box,corr,alt)
    point=predict(k,m,coeff[k],bias[k])
    if point is not None:
        optical = optical_sample(k, corr if m['source']!='rescue' else None, alt if m['source']!='template' else None)
        if optical:
            point['optical'] = optical
    # Never replace a measured point, an out-of-range match, or a disagreement
    # between two accepted solvers. Current pair only, with the original optics.
    if (hull_fallback and k==1 and m is None and base_match(k,box,corr) is None):
        recovered = hull02(gray,top,box)
        if recovered:
            point, evidence = recovered
            if diagnostic is not None:
                diagnostic.update(reason='measured',method='hull02',support=evidence['n'],
                                  disparity_px=float(evidence['d']),
                                  initial_reason='match_rejected' if corr or alt else 'no_match')
            return point
    # A non-positive corrected disparity on 03 can be the distant background.
    # Never replace a positive out-of-range measurement or conflicting solutions.
    if patch_fallback and k in (0,1,2) and point is None:
        missing = m is None and base_match(k,box,corr) is None
        background = False
        if k == 2 and m:
            a,b1,c1,_ = coeff[k]
            corrected = m['d']-(a+b1*m['u']+c1*m['u']**2)
            background = corrected <= 0
            if background and diagnostic is not None:
                diagnostic['initial_corrected_px'] = float(corrected)
        if missing or background:
            # Bound all retries together. Keep the acquisition timestamp and
            # leave 20 ms for publication under AutoFeed's 400 ms limit.
            begin = time.monotonic_ns()
            age = time.time_ns()-stamp
            if not 0 <= age < 380_000_000:
                if diagnostic is not None:
                    diagnostic.update(reason='stale',patch_reason='stale_frame')
                return None
            deadline = begin + 380_000_000-age
            recovered = patch_range(k,gray,top,box,diagnostic,deadline_ns=deadline)
            if time.monotonic_ns() >= deadline:
                if diagnostic is not None:
                    diagnostic.update(reason='stale',patch_reason='stale_frame')
                return None
            if recovered:
                point, evidence = recovered
                if diagnostic is not None:
                    reason = 'depth_range' if background else ('match_rejected' if corr or alt else 'no_match')
                    diagnostic.update(reason='measured',method='patch_range',initial_reason=reason,
                                      background=background, **evidence)
                return point
    if diagnostic is not None:
        diagnostic['reason'] = ('measured' if point else 'depth_range' if m else
                                'match_rejected' if corr or alt else 'no_match')
        if m:
            diagnostic.update(method=m.get('source','template'), disparity_px=float(m['d']))
    return point

assert len(MOUNTS)==len(BASE)==3 and BASE[0]==BASE[2]
