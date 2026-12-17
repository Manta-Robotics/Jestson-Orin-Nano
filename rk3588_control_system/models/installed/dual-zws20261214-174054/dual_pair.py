"""双路检测入口。使用两套设备的固定身份，不强占预览服务，不发送控制数据。"""
import sys,subprocess,os
from stereo_install import D,ROOT,resolve,sha,write,read
from pathlib import Path
import json
devices=['/dev/v4l/by-id/usb-USB_Camera_USB_Camera-video-index0',
         '/dev/v4l/by-id/usb-STYT_241029_K_USB_Camera_01.00.00-video-index0']
def identify():
    nodes=[Path(p).resolve(strict=True) for p in devices]
    assert len(set(nodes))==2
    for dev,usb in zip(nodes,['15aa:1555','1bcf:0b15']):
        base=(Path('/sys/class/video4linux')/dev.name/'device').resolve().parent
        assert ':'.join((base/key).read_text().strip() for key in ('idVendor','idProduct'))==usb
        desc=subprocess.check_output(['v4l2-ctl','-d',str(dev),'--list-formats-ext'],text=True)
        assert '2560x720' in desc and 'MJPG' in desc
    return [str(n) for n in nodes]
def check():
    import cv2,numpy as np
    sys.path.insert(0,str(ROOT/'scripts'))
    from stereo_vessel_worker import load_vessel,predict_vessel_detection
    from three_stereo import Detector,ThreeStereo,split_pair
    spec=resolve()
    assert spec['available'] and spec['path']==str(D/'vessel.engine')
    engine=load_vessel(dict(target_type='vessel',model_id='vessel',model=spec))
    assert engine is not None
    data=[[cv2.imread(str(D/'sample'/f'{n}_{eye}.jpg')) for eye in 'LR'] for n in range(3)]
    results=[]
    for pair in data:
        for im in pair:
            hit,_=predict_vessel_detection(engine,im,None,False)
            results.append(hit[1] if hit else None)
    assert [s is not None for s in results]==[True,True,False,False,True,True],results
    assert engine.names=={0:'vessel'}
    det=Detector.__new__(Detector)
    det.predict=det.predict_yolo
    det.model=engine
    mux=ThreeStereo(det,eye='both')
    samples=[]
    for seq in range(3):
        for channel in [0,1]:
            n=(seq+channel)%3
            r=mux.process(channel,seq,data[n],video_s=seq*.08)
            assert (r['camera'],r['frame'])==(channel,seq)
            assert r['status']==('no_target' if n==1 else 'both_boxes'),r
            samples.append(r)
    shots=[]
    for channel,name in enumerate(['15aa-1555','1bcf-0b15']):
        im=cv2.imread(str(D/'captures'/(name+'.png')))
        assert im is not None and im.shape[1]*9==im.shape[0]*32
        eyes=split_pair(cv2.resize(im,(2560,720)),180)
        r=mux.process(channel,10,eyes)
        shots.append(dict(usb=name,preview_shape=im.shape,output=r))
    result=dict(engine_sha256=sha(D/'vessel.engine'),devices=devices,nodes=identify(),
      worker_scores=results,dual_test=samples,preview_tests=shots,preview_pair=read(D/'captures/pair.json'))
    assert result['engine_sha256']==read(D/'engine_check.json')['engine_sha256']
    write(D/'acceptance.json',json.dumps(result,indent=2).encode())
    print('PASS',result['engine_sha256'],results,result['nodes'],[r['status'] for r in samples],[u['output']['status'] for u in shots])
if __name__=='__main__':
    if sys.argv[1:]==['--check']:check()
    else:
        import argparse
        parser=argparse.ArgumentParser()
        parser.add_argument('--cycles',type=int,default=60)
        parser.add_argument('--eye',choices=['L','R','both'],default='L')
        args=parser.parse_args()
        nodes=identify()
        if any(subprocess.run(['fuser',node],capture_output=True).returncode==0 for node in nodes):
            raise SystemExit('相机正由现有服务占用，未启动重复采集。')
        assert resolve()['path']==str(D/'vessel.engine')
        os.execv(sys.executable,[sys.executable,str(D/'three_stereo.py'),'--devices',*devices,'--eye',args.eye,'--cycles',str(args.cycles)])

