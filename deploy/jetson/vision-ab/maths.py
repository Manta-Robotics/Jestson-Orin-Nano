from pathlib import Path
from statistics import median
import numpy as np, cv2 as cv, math,time,json,body,match
root=Path(__file__).resolve().parent
cfg=json.loads((root/'left-cal.json').read_bytes())
config=json.loads((root/'calibration.json').read_bytes())
params=config['full']
bias=config['angle_bias_deg']['full']
cv.setNumThreads(1)
def ray(k,x,y):
    a=body.bearing(k,x,y)
    angle=math.degrees(a)*(1-k)
    weight=max(0.,min(1.,(angle+5)/15,(73-angle)/10)) if k!=1 else 0.
    return body.origin_dir(k,a+math.radians(bias[k]*weight))

def recover(pair,box,score):
    x,y,r,b=box
    if not (score>=.60 and 3<=x<r<=1276 and 3<=y<b<=716 and r-x>=22 and b-y>=14):return
    top=max(0,round(719-b)-72)
    stop=min(720,round(719-y)+73)
    m=match.measure(cv.cvtColor(pair[top:stop],cv.COLOR_BGR2GRAY),top,box)
    if not m or min(m['score'],m['reverse'])<.8 or min(m['margin'],m['rev_margin'])<.04 or m['back']>1.6:return
    # The original raw 01 rig has a vertical offset. Check individual matches in raw sensor space.
    if abs(m['dy']-10)>3.5 or len(m['pts'])<6:return
    p=np.array(m['pts'])
    ds=p[:,0]-p[:,2]
    center=median(ds)
    valid=(np.abs(ds-center)<1.3)&(np.abs(p[:,3]-p[:,1]-m['dy'])<1.1)&(p[:,4]>.84)
    pts=p[valid]
    if len(pts)<max(6,.55*len(p)) or abs(center+m['dx'])>1.25:return
    if np.ptp(pts[:,0])<.3*(r-x) or np.ptp(pts[:,1])<.2*(b-y):return
    # Fixed prior calibration uses the same mix of NCC and subpixel LK disparities.
    u=((x+r)/2-640)/640
    disparity=-m['dx']*.55+.45*median(ds[valid])
    if not all(l<=v<=h for v,l,h in zip((u,disparity),*cfg['domain'])):return
    a,b1,c,d=cfg['coef']
    inv=a+b1*u+c*u*u+d*(disparity-54)/40
    if not 1/6.5<inv<1/.45:return
    line=ray(0,(x+r)/2,(y+b)/2)
    xy=[line[0]+line[2]/inv,line[1]+line[3]/inv]
    if not .45<math.hypot(*xy)<6.5:return
    return dict(xy=xy,ray=line,disparity=round(disparity,3),score=round(m['score'],4),count=len(pts),
                pts=np.round([1279,719,1279,719]-pts[:,:4],2).tolist(),box=box)

def landmarks(im,box):
    x,y,r,b=box
    w,h=r-x,b-y
    left=max(0,int(x+.1*w));top=max(0,int(y+.12*h))
    roi=im[top:int(b-.13*h),left:int(r-.1*w)]
    if roi.size<85:return
    a=cv.goodFeaturesToTrack(roi,40,.005,3,blockSize=4)
    return None if a is None else a[:,0]+np.float32([left,top])

def follow(a,b,old,box):
    if old is None or len(old)<5:return
    kw=dict(winSize=(15,15),maxLevel=3,criteria=(3,18,.01))
    new,s,e=cv.calcOpticalFlowPyrLK(a,b,old,None,**kw)
    back,z,_=cv.calcOpticalFlowPyrLK(b,a,new,None,**kw)
    ok=(s[:,0]==1)&(z[:,0]==1)&(e[:,0]<21)&(np.linalg.norm(old-back,axis=1)<1.)
    if ok.sum()<max(5,len(old)*.5):return
    prev,now=old[ok],new[ok]
    mat,mask=cv.estimateAffinePartial2D(prev,now,method=cv.RANSAC,ransacReprojThreshold=1.7,maxIters=80)
    if mat is None or mask.sum()<max(5,.65*len(now)):return
    take=mask.ravel().astype(bool)
    prev,now=prev[take],now[take]
    x,y,r,b=box
    if np.ptp(prev[:,0])<.25*(r-x) or np.ptp(prev[:,1])<.12*(b-y):return
    scale=np.linalg.norm(mat[0,:2])
    if not .82<scale<1.21 or abs(math.atan2(mat[1,0],mat[0,0]))>.25:return
    xx,yy=mat@np.array([(x+r)/2,(y+b)/2,1])
    w,h=(r-x)*scale,(b-y)*scale
    if not (w/2<xx<1280-w/2 and h/2<yy<720-h/2) or math.hypot(xx-(x+r)/2,yy-(y+b)/2)>105:return
    return now,[xx-w/2,yy-h/2,xx+w/2,yy+h/2],np.c_[prev,now].round(1).tolist()
def check(pair,box):
    x,y,r,b=box
    top=max(0,round(719-b)-72)
    stop=min(720,round(719-y)+73)
    crop=cv.cvtColor(pair[top:stop],6)
    return match.measure(crop,top,box),crop,top

def tiles(crop,top,box,m):
    # Local zero-mean normalized patches tolerate gain/exposure differences.
    # Seed from a whole-boat peak, then require a separate reverse search per corner.
    a,b=np.hsplit(crop,2)
    x,y,r,h=box
    x0=round(1279-r+.09*(r-x));x1=round(1279-x-.09*(r-x))
    y0=round(719-h+.10*(h-y))-top;y1=round(719-y-.10*(h-y))-top
    pts=cv.goodFeaturesToTrack(a[y0:y1,x0:x1],35,.005,4,blockSize=4)
    if pts is None:return []
    dx,dy=round(m['dx']),round(m['dy'])
    rr=max(6,min(11,round((h-y)*.22)))
    out=[]
    for u,v in pts[:,0]+np.array([x0,y0]):
        hit=match.peak(a,b,u,v,rr,rr,dx,dy,9,5)
        if not hit:continue
        p,q,sc,gap=hit
        if abs(p-u-m['dx'])>2.4 or abs(q-v-m['dy'])>1.6 or sc<.79 or gap<.032:continue
        rev=match.peak(b,a,p,q,rr,rr,-dx,-dy,9,5)
        if not rev or rev[2]<.78 or rev[3]<.025 or math.hypot(rev[0]-u,rev[1]-v)>1.1:continue
        out.append([u,v+top,p,q+top,sc])
    return out

def refine(k,pair,row,lower=False):
    box=row['box']
    x,y,r,b=box
    if not (.60<=row['score']<=1 and 3<=x<r<=1276 and 3<=y<b<=716 and r-x>=22 and b-y>=14):return
    region=[x,y+.45*(b-y),r,b] if lower else box
    m,crop,top=check(pair,region)
    if not m or min(m['score'],m['reverse'])<.74 or min(m['margin'],m['rev_margin'])<.03 or m['back']>1.6:return
    if abs(m['dy']-(-14 if k==1 else -2.5))>3.5:return
    pts=m['pts']
    method='LK'
    if len(pts)<7:
        pts=tiles(crop,top,region,m)
        method='NCC'
    if len(pts)<5:return
    p=np.array(pts)
    ds=p[:,0]-p[:,2]
    center=median(ds)
    valid=(np.abs(ds-center)<1.5)&(np.abs(p[:,3]-p[:,1]-m['dy'])<1.35)&(p[:,4]>=.79)
    pts=p[valid]
    if len(pts)<max(5,.55*len(p)) or abs(center+m['dx'])>1.5:return
    if np.ptp(pts[:,0])<.26*(r-x) or np.ptp(pts[:,1])<.14*(b-region[1]):return
    if lower:
        if min(m['score'],m['reverse'])<.8 or m['back']>1.1:return
        method+='-hull'
    cx,cy=(x+r)/2,(y+b)/2
    theta=body.bearing(k,cx,cy)
    if abs(theta)>math.radians(73) or abs(cy-(220 if k==1 else 360))>65:return
    f=.5/(body.bearing(k,cx+.25,cy)-body.bearing(k,cx-.25,cy))
    d=-m['dx']*.55+.45*median(ds[valid])
    lens=dict(u=(cx-640)/640,d=d,g=f*body.BASE[k]*math.cos(theta),angle=theta)
    q=body.predict(k,lens,params[k],bias[k])
    if not q or not .45<q['m']<6.5:return
    return dict(xy=[q['x'],q['y']],ray=ray(k,cx,cy),disparity=round(d,3),score=round(m['score'],4),count=len(pts),
                pts=np.round([1279,719,1279,719]-pts[:,:4],2).tolist(),box=box,method=method)
