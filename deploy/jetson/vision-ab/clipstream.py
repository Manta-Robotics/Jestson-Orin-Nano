import subprocess as sp,threading,re,numpy as np
from queue import Queue
def stream(path,begin,duration):
    proc=sp.Popen(['ffmpeg','-nostdin','-hide_banner','-nostats','-threads','2',
                   '-ss',str(begin),'-i',str(path),'-t',str(duration),'-an','-filter_threads','1',
                   '-vf','showinfo','-vsync','0','-pix_fmt','bgr24','-threads','1','-f','rawvideo','-'],
                  stdout=sp.PIPE,stderr=sp.PIPE)
    pts=Queue()
    def timestamps():
        for line in proc.stderr:
            t=re.search(rb'n:\s*(\d+)\s+pts:\s*-?\d+\s+pts_time:\s*([-0-9.e+]+)',line)
            if t:pts.put((int(t[1]),float(t[2])))
            elif b'error' in line.lower():print(line[:200],file=sys.stderr)
        pts.put(None)
    threading.Thread(target=timestamps,daemon=True).start()
    try:
        i=0
        while True:
            data=proc.stdout.read(2560*720*3)
            if not data:break
            n,t=pts.get(timeout=10)
            assert n==i and 0<=t<duration,(n,i,t)
            yield n,t,np.frombuffer(data,np.uint8).reshape(720,2560,3)
            i+=1
        if proc.wait()!=0 or i==0:raise RuntimeError('video decode failed')
    finally:
        if proc.poll() is None:proc.kill();proc.wait()

