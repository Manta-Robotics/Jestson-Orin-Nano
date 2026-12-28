import math,cv2 as c,numpy as np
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
