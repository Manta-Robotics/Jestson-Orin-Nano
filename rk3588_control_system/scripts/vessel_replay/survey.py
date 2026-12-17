"""Jetson read-only sparse survey. Each file considered separately, detector state reset on seek."""
import sys,cv2 as cv,numpy as np,subprocess as sp,json,re,time,threading
from pathlib import Path
from queue import Queue
root=Path(__file__).resolve().parents[2]
view=root/'models/installed/dual-zws20261214-174054/zws20261214-182346'
sys.path[:0]=[str(view),str(view.parent),str(root/'scripts')]
from fast_preview import PreviewDetector
from three_stereo import ThreeStereo
from manta_preview_xy import locate_frame
from preview_rescue import PreviewRescue
cv.setNumThreads(1)
rescue=PreviewRescue(view/'main-optics.json',root/'data/calibration/stereo-usb-1280x720.npz')
det=PreviewDetector(view.parent/'vessel.engine')
det.validate()
def sample(video,k,dense):
    probe=sp.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=width,height,duration','-of','json',str(video)],timeout=12)
    spec=json.loads(probe)['streams'][0]
    length=float(spec['duration'])
    w,h=spec['width'],spec['height']
    record=dict(file=video.name,k=k,width=w,height=h,duration=length,samples=[])
    def decode(keys):
        cmd=['ffmpeg','-nostdin','-hide_banner','-loglevel','info','-nostats','-threads','1']
        if keys:cmd+=['-skip_frame','nokey']
        cmd+=['-i',str(video),'-an','-filter_threads','1']
        if dense:gap=1.0
        else:gap=max(1,length/9)
        cmd+=['-vf',"select='isnan(prev_selected_t)+gte(t-prev_selected_t,"+str(gap)+")',showinfo",'-vsync','0','-pix_fmt','bgr24','-threads','1','-f','rawvideo','-']
        p=sp.Popen(cmd,stdout=sp.PIPE,stderr=sp.PIPE)
        q=Queue()
        def read_times():
            for line in p.stderr:
                m=re.search(rb'n:\s*(\d+)\s+pts:\s*-?\d+\s+pts_time:\s*([-0-9.e+]+)',line)
                if m:q.put(float(m[2]))
            q.put(None)
        threading.Thread(target=read_times,daemon=True).start()
        try:
            while True:
                data=p.stdout.read(w*h*3)
                if len(data)!=w*h*3:break
                t=q.get(timeout=8)
                if t is None:break
                pair=np.frombuffer(data,np.uint8).reshape(h,w,3)
                eye=cv.flip(pair[:,:w//2],-1)
                if eye.shape[:2]!=(720,1280):eye=cv.resize(eye,(1280,720))
                mux=ThreeStereo(det,'L')
                hit=mux.process(k,0,[eye,pair[:,w//2:]],video_s=t)['L']
                point=locate_frame(k,pair,hit,rescue,time.time_ns()) if hit and (w,h)==(2560,720) else None
                record['samples'].append([round(t,4),hit['xyxy'] if hit else None,round(float(hit['confidence']),3) if hit else None,
                                       [round(point['x'],3),round(point['y'],3)] if point else None])
            record['code']=p.wait(timeout=8)
        finally:
            if p.poll() is None:p.kill();p.wait()
    decode(True)
    if not record['samples']:decode(False)
    return record
try:
    files=[]
    for k,d in enumerate(['stereo','stereo_main','stereo_right']):
        for path in sorted((root/'recordings'/d).glob('*.mp4')):
            dense='--dense' in sys.argv[1:]
            files.append((dense,path,k))
    print('FILES',len(files),flush=True)
    for dense,path,k in sorted(files,key=lambda a:(not a[0],a[1].name)):
        try:row=sample(path,k,dense)
        except Exception as e:
            row=dict(file=path.name,k=k,error=str(e)[:220],samples=[])
        print('REVIEW '+json.dumps(row,allow_nan=False,separators=(',',':')),flush=True)
finally:det.close()
