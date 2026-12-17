"""Same-frame, calibrated stereo fallback for the three MANTA cameras.

A whole-target NCC search initializes a second, independent set of local
correspondences. No previous frames, size priors or other cameras enter.
"""
from pathlib import Path
import math
import cv2 as cv
import numpy as np
from main_vessel_range import MainVesselRange
from stereo_points import main_position
from stereo_vessel_worker import correct_vessel_depth

def peak(a,b,x,y,rx,ry,xlo,xhi,ylo,yhi,minimum,margin):
    """Return a sub-pixel NCC maximum only when unambiguous in this window."""
    n,m=b.shape
    if x-rx<0 or y-ry<0 or x+rx>=m or y+ry>=n:return
    xlo=max(xlo,rx);xhi=min(xhi,m-rx-1)
    ylo=max(ylo,ry);yhi=min(yhi,n-ry-1)
    if xhi-xlo<6 or yhi-ylo<2:return
    template=a[y-ry:y+ry+1,x-rx:x+rx+1]
    if np.ptp(template)<14:return
    s=cv.matchTemplate(b[ylo-ry:yhi+ry+1,xlo-rx:xhi+rx+1],template,cv.TM_CCOEFF_NORMED)
    _,score,_,(i,j)=cv.minMaxLoc(s)
    if score<minimum or not (0<i<xhi-xlo and 0<j<yhi-ylo):return
    left,right=float(s[j,i-1]),float(s[j,i+1])
    top,bottom=float(s[j-1,i]),float(s[j+1,i])
    s[max(0,j-3):j+4,max(0,i-3):i+4]=-1
    if s.max()>score-margin:return
    dx=.5*(right-left)/max(1.e-6,2*score-left-right)
    dy=.5*(bottom-top)/max(1.e-6,2*score-top-bottom)
    return xlo+i+dx,ylo+j+dy,score

class StereoRescue:
    def __init__(self,main_path,side_path):
        self.main=MainVesselRange(main_path)
        with np.load(side_path,allow_pickle=False) as f:
            self.kk=[f['kl'],f['kr']]
            self.dd=[f['dl'],f['dr']]
            r1,r2,_,pr,_=cv.fisheye.stereoRectify(f['kl'],f['dl'],f['kr'],f['dr'],(1280,720),f['r'],f['t']*.001,flags=cv.CALIB_ZERO_DISPARITY,newImageSize=(480,270),balance=0.)
        self.rr=[r1,r2];self.baseline=float(-pr[0,3]/pr[0,0])
        self.focal=(self.kk[0][0,0]+self.kk[1][0,0])*480/2560
    def rays(self,k,points,i):
        p=np.asarray(points,np.float64).reshape(-1,1,2)
        if k==1:
            m=self.main.m
            ident=str(i+1)
            K,D,R=(m[q+ident] for q in 'KDR')
            xy=cv.undistortPointsIter(p,K,D,R,None,(3,45,1e-7))[:,0]
            # The pinhole polynomial eventually folds on the edge of a wide
            # fisheye image. OpenCV can return the distorted ray on failure.
            unrot=np.c_[xy,np.ones(len(xy))]@R
            uv=cv.projectPoints(unrot,np.zeros(3),np.zeros(3),K,D)[0]
            xy[np.linalg.norm((uv-p)[:,0],axis=1)>.2]=np.nan
        else:
            xy=cv.fisheye.undistortPoints(p,self.kk[i],self.dd[i],R=self.rr[i])[:,0]
        return xy
    def solve(self,k,pts,box,coarse):
        if len(pts)<5:return
        a=np.asarray(pts,np.float64)
        l=self.rays(k,a[:,:2].copy(),0)
        r=self.rays(k,a[:,2:4].copy(),1)
        mask=(np.isfinite(l).all(1)&np.isfinite(r).all(1)&
              (np.linalg.norm(l,axis=1)<1.32)&(np.linalg.norm(r,axis=1)<1.35))
        if k==1:
            f=self.main.f; baseline=self.main.fb/f
            diff=(l[:,1]-r[:,1])*f
            mask &= abs(diff)<=4.0
        else:
            f=self.focal;baseline=self.baseline
            diff=(l[:,1]-r[:,1])*f
            mask &= (abs(diff)<=2.6) if k==0 else (abs(diff)<=8.5)
        if mask.sum()<5:return
        mask &= abs(diff-np.median(diff[mask]))<=(1.6 if k==1 else 1.05)
        disparity=(l[:,0]-r[:,0])*f
        valid=mask&(disparity>0.5)
        z=baseline*f/np.maximum(disparity,.5)
        if k==1:
            x=(l[:,0]*z-baseline/2)
            y=z*(math.cos(self.main.pitch)+l[:,1]*math.sin(self.main.pitch))
            distance=np.hypot(x,y)
        else:
            xyz=np.c_[l*z[:,None],z]@self.rr[0]
            if k==0:
                for i in range(len(a)):
                    q=correct_vessel_depth(xyz[i].tolist(),f*baseline)
                    if q is None:valid[i]=False
                    else:xyz[i]=q
            distance=np.linalg.norm(xyz,axis=1)
        valid &= (distance>=.25)&(distance<=5)
        if valid.sum()<5:return
        mid=np.median(distance[valid])
        ok=valid&(abs(distance-mid)<=max(.065,.085*mid))
        x1,y1,x2,y2=box
        ww=x2-x1;hh=y2-y1
        if ok.sum()<max(5,.60*len(pts)):return
        xy=a[ok,:2]
        if np.ptp(xy[:,0])<max(10,.28*ww) or np.ptp(xy[:,1])<max(4,.16*hh):return
        center=1280-(x1+x2)/2
        if xy[:,0].min()>center-.06*ww or xy[:,0].max()<center+.06*ww:return
        mad=float(np.median(abs(distance[ok]-np.median(distance[ok]))))
        if mad>max(.04,.04*mid):return
        value=float(np.median(distance[ok]))
        if k==1:
            ray=self.rays(k,[[center,720-(y1+y2)/2]],0)[0]
            coord=main_position(ray,value,self.main.pitch,baseline)
            if not coord:return
        else:
            X,Y,Z=np.median(xyz[ok],axis=0)
            coord=[float(baseline/2-X),float(Z)]
        return dict(m=round(value,3),camera_xy=coord,support=int(ok.sum()),matched=len(a),
                    mad=round(mad,4),score=round(float(np.median(a[ok,4])),3),
                    coarse=round(coarse,3),points=np.round(a[ok,:4],2).tolist())
    def measure(self,k,pair,box,top=0):
        if k not in (0,1,2) or pair.shape[1]!=2560 or pair.dtype!=np.uint8:return
        if box is None or len(box)!=4 or not np.isfinite(box).all():return
        x1,y1,x2,y2=box
        w=x2-x1;h=y2-y1
        if not (2<x1<x2<1278 and 2<y1<y2<718 and w>=22 and h>=14):return
        X=round(1280-(x1+x2)/2);Y=round(720-(y1+y2)/2)-top
        ray=self.rays(k,[[X,Y+top]],0)[0]
        if not np.isfinite(ray).all() or np.linalg.norm(ray)>1.32:return
        if k!=1 and abs(ray[0])>.59:return
        if pair.ndim==3:
            lo=max(0,int(720-y2)-70);hi=min(720,int(720-y1)+71)
            pair=cv.cvtColor(pair[lo:hi],cv.COLOR_BGR2GRAY);top=lo;Y-=lo
        a,b=np.hsplit(pair,2)
        rx=min(70,round(.40*w));ry=min(43,round(.39*h))
        # Approximate raw search window. Only calibrated rays are used for range.
        coarse=peak(a,b,X,Y,rx,ry,X-215,X+74,Y-31,Y+31,.79,.035)
        if coarse is None:return
        u,v,score=coarse
        back=peak(b,a,round(u),round(v),rx,ry,round(u)-74,round(u)+215,round(v)-31,round(v)+31,.79,.035)
        if back is None or math.hypot(back[0]-X,back[1]-Y)>1.75:return
        dx,dy=round(u-X),round(v-Y)
        l=max(1,round(X-.43*w));t=max(1,round(Y-.41*h))
        roi=a[t:round(Y+.41*h),l:round(X+.43*w)]
        if roi.size<80:return
        features=cv.goodFeaturesToTrack(roi,52,.001,max(4,round(min(w,h)*.1)),blockSize=4)
        if features is None or len(features)<3:return
        # Supplement Shi-Tomasi corners with textured, well-spaced gradient
        # patches. A low-contrast hull can have few actual corners.
        coords=features[:,0].astype(int)
        gx=abs(cv.Sobel(roi,cv.CV_32F,1,0,ksize=3))
        maxima=cv.dilate(gx,np.ones((5,5),np.uint8))
        yy,xx=np.nonzero((gx>=maxima)&(gx>28))
        chosen=coords.tolist()
        for idx in np.argsort(-gx[yy,xx])[:40]:
            x,y=int(xx[idx]),int(yy[idx])
            if all((x-x0)**2+(y-y0)**2>=25 for x0,y0 in chosen):chosen.append((x,y))
        if len(chosen)<5:return
        # A forward/backward subpixel optical-flow pass can recover weak
        # corners that do not have a sharp independent correlation maximum.
        corners=np.array(chosen,dtype=np.float32)+np.float32([l,t])
        radius=max(5,min(13,round(.27*h)))
        params=dict(winSize=(2*radius+1,2*radius+1),maxLevel=0,
                    criteria=(3,18,.015),flags=cv.OPTFLOW_USE_INITIAL_FLOW,minEigThreshold=.00015)
        reference=corners.copy()
        target,status,cost=cv.calcOpticalFlowPyrLK(a,b,reference,corners+np.float32([dx,dy]),**params)
        reverse,valid,rev_cost=cv.calcOpticalFlowPyrLK(b,a,target,corners.copy(),**params)
        ok=(status[:,0]>0)&(valid[:,0]>0)&(cost[:,0]<12)&(rev_cost[:,0]<12)
        ok&=np.linalg.norm(reverse-corners,axis=1)<.60
        ok&=(np.abs((target-corners)[:,0]-dx)<4)&(np.abs((target-corners)[:,1]-dy)<2)
        pts=[]
        for (x,y),(ux,uy) in zip(corners[ok],target[ok]):
            x=int(x);y=int(y)
            if min(x,ux,1280-x,1280-ux)<radius+1:continue
            one=a[y-radius:y+radius+1,x-radius:x+radius+1]
            if np.ptp(one)<18:continue
            two=cv.getRectSubPix(b,params['winSize'],(float(ux),float(uy)))
            conf=float(cv.matchTemplate(one,two,cv.TM_CCOEFF_NORMED)[0,0])
            if conf>=.85:pts.append([x,y+top,float(ux),float(uy)+top,conf])
        hit=self.solve(k,pts,box,score)
        if hit:return dict(hit,method='lk')
        for r in (max(5,min(10,round(.24*h))),max(6,min(13,round(.34*h)))):
            pts=[]
            for px,py in chosen:
                x,y=l+px,t+py
                m=peak(a,b,x,y,r+2,r,x+dx-14,x+dx+14,y+dy-4,y+dy+4,.80,.038)
                if not m:continue
                ux,uy,conf=m
                if abs(ux-x-dx)>5 or abs(uy-y-dy)>2.25:continue
                back=peak(b,a,round(ux),round(uy),r+2,r,x-14,x+14,y-4,y+4,.80,.038)
                if not back or math.hypot(x-back[0],y-back[1])>1.35:continue
                pts.append([x,y+top,ux,uy+top,conf])
            hit=self.solve(k,pts,box,score)
            if hit:return dict(hit,method="ncc")
