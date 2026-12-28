"""复用已校验的 TensorRT 单目标引擎，固定 640 方形输入。"""
from pathlib import Path
import ctypes as c
import time,json,hashlib,sys
import cv2,numpy as np

D=Path(__file__).resolve().parent.parent
class PreviewDetector:
    def __init__(self,path,shared=None):
        self.assets = shared.assets if shared is not None else Path(path).parent
        self.stream = c.c_void_p()
        self.ptrs = []
        self.upload = None
        try:
            self._load(path,shared)
            try:
                from manta_cuda import RGBUpload
                self.upload = RGBUpload(self.stream)
                mode = ('fused eye640' if getattr(self.upload,'eye_kernel',None) is not None
                        else 'RGB normalization only')
                print(f'Preview CUDA {mode} enabled',file=sys.stderr,flush=True)
            except (ImportError, OSError, AttributeError, RuntimeError) as error:
                print(f'Preview CPU preprocessing: {error}',file=sys.stderr,flush=True)
        except Exception:
            self.close()
            raise

    def _load(self, path, shared):
        import tensorrt as trt
        self.cuda=c.CDLL('libcudart.so.12')
        self.call('cudaSetDevice',0)
        self.call('cudaStreamCreateWithFlags',c.byref(self.stream),1)
        if shared is not None:
            self.log, self.runtime, self.engine = shared.log, shared.runtime, shared.engine
        else:
            self.log=trt.Logger(trt.Logger.WARNING)
            self.runtime=trt.Runtime(self.log)
            blob=path.read_bytes()
            assert hashlib.sha256(blob).hexdigest()==json.loads((self.assets/'engine_check.json').read_text())['engine_sha256']
            n=int.from_bytes(blob[:4],'little')
            assert json.loads(blob[4:n+4])['names']=={'0':'vessel'}
            self.engine=self.runtime.deserialize_cuda_engine(blob[n+4:])
        self.ctx=self.engine.create_execution_context()
        if self.ctx is None:
            raise RuntimeError('Cannot create TensorRT context')
        assert self.engine.num_io_tensors==2
        for i in range(2):
            name=self.engine.get_tensor_name(i)
            shape=tuple(self.engine.get_tensor_shape(name))
            dtype=np.dtype(trt.nptype(self.engine.get_tensor_dtype(name)))
            assert dtype in (np.float32,np.float16)
            ptr=c.c_void_p()
            size=c.c_size_t(int(np.prod(shape))*dtype.itemsize)
            self.call('cudaMalloc',c.byref(ptr),size)
            self.ptrs.append(ptr)
            assert self.ctx.set_tensor_address(name,ptr.value)
            if self.engine.get_tensor_mode(name)==trt.TensorIOMode.INPUT:
                assert shape==(1,3,640,640)
                self.source=ptr
                self.dtype=dtype
            else:
                assert shape==(1,5,8400)
                self.dest=ptr
                self.out=np.empty(shape,dtype=dtype)

    def close(self):
        """Release only this detector's allocations, on its inference thread."""
        errors = []

        def release(name, arg):
            try:
                self.call(name, arg)
            except RuntimeError as error:
                errors.append(str(error))

        # Drain pending work before dropping TensorRT's bindings. During a
        # failed load only a subset of the stream and buffers may exist.
        if self.stream:
            release('cudaStreamSynchronize', self.stream)
        if self.upload is not None:
            self.upload.close()
            self.upload = None
        self.ctx = None
        while self.ptrs:
            release('cudaFree', self.ptrs.pop())
        self.source = self.dest = self.out = None
        if self.stream:
            release('cudaStreamDestroy', self.stream)
            self.stream = None
        self.engine = None
        self.runtime = None
        self.log = None
        if errors:
            raise RuntimeError(', '.join(errors))

    def call(self,name,*args):
        code=getattr(self.cuda,name)(*args)
        if code:raise RuntimeError(f'{name} {code}')
    def _send(self, image, eye=False, crop=False):
        if self.upload is None:
            return False
        try:
            if eye:
                send = getattr(self.upload,'send_eye',None)
            elif crop:
                send = getattr(self.upload,'send_crop',None)
            else:
                send = self.upload.send
            return send is not None and send(image, self.source, self.dtype)
        except (RuntimeError, OSError) as error:
            self.upload.close()
            self.upload = None
            print(f'Preview CPU preprocessing: {error}',file=sys.stderr,flush=True)
            return False

    def predict_eye(self, image):
        if not self._send(image, eye=True):
            return NotImplemented
        return self._infer()

    def predict_crop(self, image):
        if not self._send(image, crop=True):
            return NotImplemented
        return self._infer()

    def __call__(self,rgb):
        if not self._send(rgb):
            x=cv2.dnn.blobFromImage(rgb,scalefactor=1/255.).astype(self.dtype,copy=False)
            self.call('cudaMemcpyAsync',self.source,c.c_void_p(x.ctypes.data),c.c_size_t(x.nbytes),1,self.stream)
        return self._infer()

    def _infer(self):
        if not self.ctx.execute_async_v3(self.stream.value):raise RuntimeError('TRT execution failed')
        y=self.out
        self.call('cudaMemcpyAsync',c.c_void_p(y.ctypes.data),self.dest,c.c_size_t(y.nbytes),2,self.stream)
        self.call('cudaStreamSynchronize',self.stream)
        a,b,w,h,score=map(float,y[0,:,y[0,4].argmax()])
        return [a-w*.5,b-h*.5,a+w*.5,b+h*.5,score]
    def measure(self,eye,hint,deadline):
        from small_detector import detect_one,refine
        primary=detect_one(self,eye)
        if deadline and time.monotonic_ns()>=deadline:return None,False
        return refine(self,eye,primary,hint)
    def validate(self):
        from small_detector import detect_one
        ref=json.loads((self.assets/'engine_check.json').read_text())
        for item in ref['samples']:
            arr=cv2.imread(str(self.assets/'sample'/item['file']))
            hit=detect_one(self,arr)
            assert bool(hit and hit['confidence']>=.60)==bool(item['boxes']),(item['file'],hit)
            if item['boxes']:
                match=item['boxes'][0]
                assert abs(match[4]-hit['confidence'])<.04 and max(abs(a-b) for a,b in zip(match,hit['xyxy']))<5,(item['file'],hit)
if __name__=='__main__':
    import sys
    sys.path.insert(0,str(D))
    cv2.setNumThreads(1)
    model=PreviewDetector(D/'vessel.engine')
    model.validate()
    x=cv2.imread(str(D/'sample/0_L.jpg'))
    t=time.monotonic()
    for i in range(40):model.measure(x,None,None)
    print('6 samples passed, mean ms',round((time.monotonic()-t)*25,2))

