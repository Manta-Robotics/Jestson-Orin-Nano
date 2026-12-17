import cv2,math,json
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
MOUNTS=((-0.184,-0.184,-67.6),(0.,0.,0.),(0.184,-0.184,67.6))
BASE=(.05921791,.06269198,.05921791)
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


def locate_frame(k,pair,box,rescue,stamp):
    b=box['xyxy']
    top=max(0,round(719-b[3])-72)
    stop=round(719-b[1])+73
    gray=cv2.cvtColor(pair[top:stop],cv2.COLOR_BGR2GRAY)
    corr=raw_measure(gray,top,b)
    old=rescue.cache[k]
    alt=old[1] if old and old[0][1]==stamp and tuple(b)==old[0][2] else rescue.matcher.measure(k,pair,b)
    m=combine_matches(k,box,corr,alt)
    return predict(k,m,coeff[k],bias[k])

assert tuple(map(tuple,params["mounts"]))==MOUNTS and tuple(params["baseline_m"])==BASE
