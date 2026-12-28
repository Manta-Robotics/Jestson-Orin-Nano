"""02 主双目船体测距。只向预览帧输出距离，不向定位或控制通道发布。"""
import json,time
from pathlib import Path
import cv2
import numpy as np
from stereo_points import main_position
from manta_cuda import template_match

class MainVesselRange:
    def __init__(self, path=None):
        cfg = json.loads(Path(path or Path(__file__).with_name('main-optics.json')).read_bytes())
        cap = cfg['capture']
        if (cfg['model']!='pinhole' or cfg['translation_unit']!='m'
                or cap['frame_size']!=[2560,720] or cap['physical_left_half']!=1
                or 'VID_1BCF&PID_0B15' not in cap['camera']):
            raise ValueError('unexpected main stereo calibration')
        self.m = {k:np.asarray(v,np.float64) for k,v in cfg['matrices'].items()}
        self.f = float(self.m['P1'][0,0])
        self.fb = float(-self.m['P2'][0,3])
        site=cfg['main_display_alignment']
        delta=np.asarray(site['right_rectified_rotation_rad'],np.float64)
        self.pitch=float(site['mount_pitch_rad'])
        if not (.04 < self.fb/self.f < .09 and np.isfinite(delta).all()
                and np.linalg.norm(delta)<.08 and abs(self.pitch)<.65):
            raise ValueError('invalid metric scale')
        self.m['R2']=cv2.Rodrigues(delta)[0]@self.m['R2']

    @staticmethod
    def peak(a,b,x,y,lo,hi,r):
        """同一极线上寻找唯一匹配峰，容许上下各 2 像素残差。"""
        lo=max(lo,r)
        hi=min(hi,b.shape[1]-r-1)
        if hi-lo<6 or y<r+2 or y+r+2>=a.shape[0] or x<r or x+r>=a.shape[1]:return
        patch=a[y-r:y+r+1,x-r:x+r+1]
        search=b[y-r-2:y+r+3,lo-r:hi+r+1]
        corr=template_match(search,patch,cv2.TM_CCOEFF_NORMED)
        _,s,_,(i,j)=cv2.minMaxLoc(corr)
        if s<.78 or i==0 or i+1==corr.shape[1]:return
        left,right=float(corr[j,i-1]),float(corr[j,i+1])
        corr[:,max(0,i-3):i+4]=-1
        if corr.max()>s-.045:return
        dx=.5*(right-left)/max(2*s-left-right,1e-6)
        return lo+i+dx,y+j-2

    def annotate(self,pair,stamp,meta,observation):
        """距离只跟随当前实测船框。失败不影响画面或其他相机。"""
        meta.pop('range_m',None)
        meta.pop('camera_xy',None)
        meta.pop('main_ground_m',None)
        meta['range_test']='waiting'
        if (meta.get('ts')!=stamp//1000000 or meta.get('state')!='detected'
                or meta.get('target')!='vessel' or meta.get('tracking_state')!='observed'
                or not observation or not observation.get('measured_box')
                or not .6<=meta.get('score',0)<=1):return
        if not 0<=time.time_ns()-stamp<420_000_000:
            meta['range_test']='expired'
            return
        try:
            hit=self.measure(pair,observation['measured_box'])
            if not 0<=time.time_ns()-stamp<500_000_000:
                meta['range_test']='expired'
                return
            meta['range_test']='target'
            if hit:
                meta['main_ground_m']=meta['range_m']=hit['m']
                meta['camera_xy']=hit.get('camera_xy')
        except (cv2.error,ValueError,ArithmeticError,TypeError) as err:
            meta['range_test']='error'
            print('02 range unavailable',type(err).__name__,flush=True)

    def measure(self,pair,box):
        if pair.shape!=(720,2560,3) or len(box)!=4 or not np.isfinite(box).all():return
        x1,y1,x2,y2=box
        if not (2<x1<x2<1278 and 2<y1<y2<718 and x2-x1>=22 and y2-y1>=14):return
        # 模型输入为原始第一眼转正 180 度。先把框还原，再按标定时的左右顺序立体校正。
        l,t,r,b=1280-x2,720-y2,1280-x1,720-y1
        m=self.m
        center=np.array([[(l+r)/2,(t+b)/2]],np.float64)
        ray=cv2.undistortPointsIter(center,m['K1'],m['D1'],m['R1'],None,(3,18,1e-8))[0,0]
        if not np.isfinite(ray).all() or np.linalg.norm(ray)>1.35:return
        # 局部重映射，避免在 Jetson 上对每帧两个完整 720p 图像做稠密立体匹配。
        f=self.f*min(.92,210/(r-l),150/(b-t))
        fb=self.fb*f/self.f
        maxd=int(np.ceil(fb/.27))+4
        hw=min(180,int((r-l)*f/self.f*.82)+18)
        hh=min(130,int((b-t)*f/self.f*.86)+16)
        size=(2*hw+2*maxd,2*hh)
        cx=hw+maxd-f*ray[0]
        cy=hh-f*ray[1]
        proj=np.array([[f,0,cx],[0,f,cy],[0,0,1]],np.float64)
        eyes=[]
        for i in (1,2):
            u,v=cv2.initUndistortRectifyMap(m[f'K{i}'],m[f'D{i}'],m[f'R{i}'],proj,size,cv2.CV_32FC1)
            raw=pair[:,1280*(i-1):1280*i]
            eyes.append(cv2.cvtColor(cv2.remap(raw,u,v,cv2.INTER_LINEAR),cv2.COLOR_BGR2GRAY))
            if i==1:
                left_x,left_y=u,v
        a,c=eyes
        # 先按原参数读取船身中心。中心贴图不足时，才从同帧两端补充交叉验证。
        for wide in (False,True):
            dx,dy=(.055*(r-l),.07*(b-t)) if wide else (.12*(r-l),.15*(b-t))
            mask=((left_x>l+dx)&(left_x<r-dx)&(left_y>t+dy)&(left_y<b-dy)).astype(np.uint8)
            value=self.match(a,c,mask,maxd,cx,cy,f,fb,wide,hw+maxd,(r-l)*f/self.f,(b-t)*f/self.f)
            if value:
                value['camera_xy']=main_position(ray,value['raw_m'],self.pitch,self.fb/self.f)
                return value
            if (r-l)*f/self.f<80:return

    def match(self,a,c,mask,maxd,cx,cy,f,fb,wide,center,width,height):
        count,quality,spacing,radius=(54,.002,7,12) if wide else (48,.012,5,9)
        pts=cv2.goodFeaturesToTrack(a,count,quality,spacing,mask=mask,blockSize=5)
        if pts is None or len(pts)<5:return
        measurements=[]
        for x,y in pts[:,0].astype(int).tolist():
            right=self.peak(a,c,x,y,x-maxd,x,radius)
            if not right:continue
            rx,ry=right
            d=x-rx
            if d<fb/7 or d>fb/.28:continue
            back=self.peak(c,a,round(rx),ry,round(rx),round(rx)+maxd,radius)
            if not back or abs(x-back[0])>1.25 or abs(y-back[1])>1:continue
            # 还原 3D 点。相机倒装，原始传感器 y 轴朝上。依据安装俯仰投影到水平面。
            z=fb/d
            across=z*(x-cx-d/2)/f
            up=z*(y-cy)/f
            ahead=z*np.cos(self.pitch)+up*np.sin(self.pitch)
            distance=np.hypot(across,ahead)
            if .25<=distance<=5 and ahead>0:measurements.append((distance,x,y))
        if len(measurements)<5:return
        rows=np.array(measurements)
        median=np.median(rows[:,0])
        ok=rows[np.abs(rows[:,0]-median)<=max(.065,.085*median)]
        if not wide and (len(ok)>=max(5,.60*len(rows)) and np.ptp(ok[:,1])>=max(10,.16*width)
                and np.ptp(ok[:,2])>=max(4,.10*height)):
            raw_m=float(np.median(ok[:,0]))
            return dict(m=round(raw_m,3),raw_m=round(raw_m,4),support=len(ok),matched=len(rows))
        if wide:return self.oblique(rows,center,width)

    @staticmethod
    def oblique(rows,center,width):
        # 侧向船体的两个端点不等距。仅在中心两侧都有分散且相互一致的
        # 独立匹配时按逆距离内插，禁止从一小片背景向框中央外推。
        if len(rows)<6 or width<80:return
        ends=[]
        for side in (-1,1):
            group=rows[(rows[:,1]-center)*side>.17*width]
            if len(group)<3:return
            middle=np.median(group[:,0])
            group=group[np.abs(group[:,0]-middle)<max(.04,.07*middle)]
            if len(group)<3 or np.ptp(group[:,2])<6:return
            ends.append(np.median(group,axis=0))
        (z1,x1,_),(z2,x2,_)=ends
        if x2-x1<width*.45 or abs(z1-z2)>min(.40,.35*min(z1,z2)):return
        slope=(1/z2-1/z1)/(x2-x1)
        estimate=1/z1+(center-x1)*slope
        residual=np.abs((1/z1+(rows[:,1]-x1)*slope)*rows[:,0]-1)
        count=int((residual<=.08).sum())
        if count<max(6,.75*len(rows)) or not .25<=1/estimate<=5:return
        return dict(m=round(float(1/estimate),3),raw_m=round(float(1/estimate),4),
                    support=count,matched=len(rows),oblique=True)
