"""复用已校验的 TensorRT 单目标引擎，固定 640 方形输入。"""
from pathlib import Path
import ctypes as c
import time,json,hashlib
import cv2,numpy as np

D=Path(__file__).resolve().parent.parent
class PreviewDetector:
    def __init__(self,path):
        self.stream = c.c_void_p()
        self.ptrs = []
        try:
            self._load(path)
        except Exception:
            self.close()
            raise

    def _load(self, path):
        import tensorrt as trt
        self.cuda=c.CDLL('libcudart.so.12')
        self.call('cudaSetDevice',0)
        self.call('cudaStreamCreate',c.byref(self.stream))
        self.log=trt.Logger(trt.Logger.WARNING)
        self.runtime=trt.Runtime(self.log)
        blob=path.read_bytes()
        assert hashlib.sha256(blob).hexdigest()==json.loads((D/'engine_check.json').read_text())['engine_sha256']
        n=int.from_bytes(blob[:4],'little')
        assert json.loads(blob[4:n+4])['names']=={'0':'vessel'}
        self.engine=self.runtime.deserialize_cuda_engine(blob[n+4:])
        self.ctx=self.engine.create_execution_context()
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
    def __call__(self,rgb):
        x=cv2.dnn.blobFromImage(rgb,scalefactor=1/255.).astype(self.dtype,copy=False)
        self.call('cudaMemcpyAsync',self.source,c.c_void_p(x.ctypes.data),c.c_size_t(x.nbytes),1,self.stream)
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
        ref=json.loads((D/'engine_check.json').read_text())
        for item in ref['samples']:
            arr=cv2.imread(str(D/'sample'/item['file']))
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

