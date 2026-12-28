"""单眼检测，置信度不足时仅在同一张图像上追加一次局部推理。"""
import os
import numpy as np
import cv2

def upright_eye(raw):
    """Keep an upright view for tracking without rotating a full CPU frame."""
    if (raw.shape == (720,1280,3) and raw.dtype == np.uint8
            and os.getenv('MANTA_CUDA_PIXELS', '1') != '0'):
        return raw[::-1, ::-1]
    return cv2.rotate(raw,cv2.ROTATE_180)

def detect_one(predict,image):
    # 输入为已转正的单眼 BGR 图像。predict 输出 640x640 等比例补边坐标。
    h,w=image.shape[:2]
    scale=min(640/w,640/h)
    width,height=round(w*scale),round(h*scale)
    xoff,yoff=(640-width)//2,(640-height)//2
    if (h,w)==(720,1280):
        fast = getattr(predict,'predict_eye',None)
    else:
        fast = getattr(predict,'predict_crop',None)
    y = fast(image) if fast is not None else NotImplemented
    # None is a valid no-detection result. Only retry unsupported inputs.
    if y is NotImplemented:
        resized=cv2.resize(image,(width,height))
        rgb=cv2.cvtColor(resized,cv2.COLOR_BGR2RGB)
        canvas=cv2.copyMakeBorder(rgb,yoff,640-height-yoff,xoff,640-width-xoff,cv2.BORDER_CONSTANT,value=(114,)*3)
        y=predict(canvas)
    if y is None:return None
    x1,y1,x2,y2,c=y
    if not np.isfinite(y).all() or c<.001 or c>1:return None
    box=np.clip((np.asarray([x1,y1,x2,y2])-[xoff,yoff,xoff,yoff])/scale,0,[w,h,w,h])
    if (box[2:]-box[:2]<2).any():return None
    return dict(xyxy=box.tolist(),confidence=float(c))

def overlap(a,b):
    x,y,r,s=a;u,v,t,w=b
    inter=max(0,min(r,t)-max(x,u))*max(0,min(s,w)-max(y,v))
    return inter/((r-x)*(s-y)+(t-u)*(w-v)-inter+1.e-9)

def refine(predict,image,full,previous=None,side=0):
    # 旧框只决定在哪里裁剪。无当前测量时返回空，不把旧框当成检测值。
    if full and full["confidence"]>=.60:
        return {**full,"source":"full"},False
    hint=full if full and full["confidence"]>=.01 else previous
    if not hint:return None,False
    x,y,r,b=hint["xyxy"]
    # 小于输入宽度 5% 的目标优先放大，其余目标给较大的窗口保留背景信息。
    if not side:side=512 if max(r-x,b-y)<.05*image.shape[1] else 640
    if r-x>side*.60 or b-y>side*.60:return None,False
    h,w=image.shape[:2]
    side=min(side,h,w)
    left=max(0,min(w-side,round((x+r-side)*.5)))
    top=max(0,min(h-side,round((y+b-side)*.5)))
    candidate=detect_one(predict,image[top:top+side,left:left+side])
    if candidate is None or candidate["confidence"]<.60:return None,True
    l,t,u,v=candidate["xyxy"]
    if min(l,t,side-u,side-v)<2:return None,True
    restored=[l+left,t+top,u+left,v+top]
    if hint is full and overlap(restored,full["xyxy"])<.35:return None,True
    if hint is previous and abs((l+u)/2+left-(x+r)/2)>max(80,1.6*(r-x)):return None,True
    if hint is previous and abs((t+v)/2+top-(y+b)/2)>max(40,b-y):return None,True
    return dict(xyxy=restored,confidence=candidate["confidence"],source="crop"),True

class Ort:
    def __init__(self,path):
        import onnxruntime as ort
        opt=ort.SessionOptions();opt.intra_op_num_threads=4
        self.sess=ort.InferenceSession(str(path),sess_options=opt,providers=["CPUExecutionProvider"])
        assert self.sess.get_inputs()[0].shape==[1,3,640,640]
    def __call__(self,rgb):
        x=np.ascontiguousarray(rgb.transpose(2,0,1)[None],dtype=np.float32)/255
        pred=self.sess.run(None,{"images":x})[0][0]
        x,y,w,h,c=map(float,pred[:,np.argmax(pred[4])])
        return [x-w/2,y-h/2,x+w/2,y+h/2,c]

