"""仅在第三路预览在线时使用高速输入。原尺寸帧只驻留在内存中，按需从本地套接字读取。"""
from pathlib import Path
import http.client, os, socket, struct, threading, time
import cv2
import numpy as np

RUN=Path('/run/manta-stereo')
HEART=RUN/'triple.active'
def active():
    try:
        return 0 <= time.time()-HEART.stat().st_mtime < 2
    except OSError:
        return False

class Tap:
    """每个双目对独立递增。消费者变慢时覆盖旧帧，采集线程不等待磁盘或编码。"""
    def __init__(self,index):
        self.path=RUN/f'triple-{index}.sock'
        self.ready=threading.Condition()
        self.latest=None
        self.seq=0
        self.stopped=False
        if self.path.is_socket() and self.path.stat().st_uid==os.getuid():
            self.path.unlink()
        self.server=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM)
        self.server.bind(str(self.path))
        os.chmod(self.path,0o600)
        self.server.listen(1)
        threading.Thread(target=self.serve,daemon=True).start()

    def publish(self,stamp,frame):
        with self.ready:
            self.seq+=1
            self.latest=(self.seq,stamp,frame)
            self.ready.notify_all()

    def close(self):
        self.stopped=True
        self.server.close()
        with self.ready:
            self.latest=None
            self.ready.notify_all()

    def serve(self):
        while not self.stopped:
            try:
                conn,_=self.server.accept()
                with conn:
                    conn.settimeout(2)
                    prev=self.seq
                    while not self.stopped:
                        with self.ready:
                            if not self.ready.wait_for(lambda:self.seq>prev or self.stopped,2) or self.stopped:break
                            prev,stamp,frame=self.latest
                        if isinstance(frame,bytes):
                            data=frame
                        else:
                            ok,data=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,95])
                            if not ok:continue
                        conn.sendall(struct.pack('!QQI',prev,stamp,len(data)))
                        conn.sendall(data)
            except (OSError,cv2.error):
                if not self.stopped:time.sleep(.02)

class FullFront:
    """已有左侧双目录像源不带曝光时间，使用板端收到完整 JPEG 的时间。仅供预览与数据采集。"""
    def __init__(self,permitted):
        self.permitted=permitted
        self.frame=None
        self.tap=Tap(0)
        threading.Thread(target=self.read,daemon=True).start()

    def read(self):
        while True:
            if not active() or not self.permitted():
                self.frame=None
                time.sleep(.2)
                continue
            conn=http.client.HTTPConnection('127.0.0.1',8098,timeout=2)
            try:
                conn.request('GET','/record.mjpg')
                r=conn.getresponse()
                if r.status!=200:raise OSError('recording source offline')
                while active() and self.permitted():
                    line=r.readline(256)
                    if not line:break
                    if not line.lower().startswith(b'content-length:'):continue
                    n=int(line.split()[1])
                    if not 1000<n<5000000 or r.readline(16).strip():break
                    jpg=r.read(n)
                    stamp=time.time_ns()
                    if len(jpg)!=n:break
                    pair=cv2.imdecode(np.frombuffer(jpg,np.uint8),cv2.IMREAD_COLOR)
                    if pair is None or pair.shape!=(720,2560,3):continue
                    self.frame=(stamp,pair,b'')
                    self.tap.publish(stamp,jpg)
            except (OSError,ValueError,http.client.HTTPException,cv2.error):
                time.sleep(.3)
            finally:
                conn.close()
                self.frame=None
            time.sleep(.1)

    def get(self):
        f=self.frame
        return f if f and self.permitted() and 0<=time.time_ns()-f[0]<250_000_000 else None
