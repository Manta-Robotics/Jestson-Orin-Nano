"""MANTA 三路双目在板端计算坐标。仅按需录像，控制页面不传输双目图像。"""
import time, json, os, sys, threading, hashlib, subprocess, urllib.request
from pathlib import Path
import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
RUN = Path('/run/manta-stereo')
FRONT = RUN/'stereo-front.jpg'
OUT = RUN/'stereo-points.json'
AUX = Path('/dev/v4l/by-id/usb-STYT_241029_K_USB_Camera_01.00.00-video-index0')
MODEL = HERE.parent
sys.path.insert(0,str(MODEL))
SCRIPTS = MODEL.parents[2]/'scripts'
sys.path.insert(0,str(SCRIPTS))
from capture_clock import wall_stamp
from stereo_preview_continuity import PreviewContinuity
from stereo_worker_overlay import worker_overlay
from stereo_ranges import PreviewRanges
from stereo_points import packet
from vessel_measurements import snapshot
from stereo_recording_source import StereoRecordingSource
cv2.setNumThreads(1)
latest = None
third_latest = None
worker_sample = None
THIRD = Path('/dev/v4l/by-path/platform-3610000.usb-usb-0:1.4.3:1.0-video-index0')
import manta_triple_input as triple
full_front=main_tap=None
# A single immutable snapshot prevents mixing an earlier task with a new target.
current_task = ('unknown', None, 0)


def task_snapshot(task):
    target = task['target_type']
    identity = (task['request_id'], task['generation'])
    since = task['requested_at_ms']
    if target is None and task.get('manual_points_since_ms') is not None:
        target = 'manual'
        since = task['manual_points_since_ms']
    return target, identity, since * 1_000_000


def preview_enabled(index, task):
    # Only the temporary viewer detects vessels on 01. In auto mode its
    # dedicated worker provides measured positions for the selected target.
    return task[0] == 'manual' or (task[0] == 'vessel' and index in (1, 2))


def capture_needed(index, recording):
    return preview_enabled(index, current_task) or bool(recording and recording.requested())


def faster():
    return full_front is not None and preview_enabled(0, current_task)


def worker_meta(sample, task, baseline):
    if (not sample or task[0] != 'vessel' or sample.get('source') != 'stereo'
            or sample.get('target_type') != 'vessel' or sample.get('status') != 'detected'
            or (sample.get('task_request_id'), sample.get('task_generation')) != task[1]
            or sample.get('depth_valid') is not True or not sample.get('position', {}).get('valid')
            or sample.get('captured_at_ms', 0)*1_000_000 < task[2]):
        return None
    diagnostics = sample.get('diagnostics') or {}
    xyz = diagnostics.get('xyz_camera_m')
    if diagnostics.get('frame') != 'camera_optical_rdf' or not xyz or len(xyz) != 3:
        return None
    # Same inverted sensor and half-baseline offset as RangeView.read().
    return dict(ts=int(sample['captured_at_ms']), target='vessel', state='detected',
                tracking_state='observed', range_test='target', score=sample['model_confidence'],
                camera_xy=[baseline*.5 - xyz[0], xyz[2]], task_generation=task[1][1])

CHANNELS = range(3)  # 左侧副双目、主双目、右侧副双目
results = [None for _ in CHANNELS]
queue = [None for _ in CHANNELS]
model_state = 'loading'

def put(path,data,stamp=None):
    temp=path.with_suffix('.writing')
    temp.write_bytes(data)
    if stamp: os.utime(temp,ns=(stamp,stamp))
    temp.replace(path)

def recording_source(env, default_port):
    try:
        port = int(os.environ.get(env, default_port))
        if 0 < port < 65536:
            return StereoRecordingSource(port)
    except (ValueError, OSError) as exc:
        print(env, 'recording unavailable:', exc, flush=True)
    return None


def auxiliary(recording=None):
    global latest
    last_error = ''
    while True:
        if not capture_needed(1, recording):
            time.sleep(.10)
            continue
        cap = None
        try:
            node = AUX.resolve(strict=True)
            parent = (Path('/sys/class/video4linux')/node.name/'device').resolve().parent
            if [(parent/n).read_text().strip() for n in ['idVendor','idProduct']] != ['1bcf','0b15']:
                raise RuntimeError('unexpected auxiliary camera')
            if subprocess.run(['fuser',str(node)],capture_output=True).returncode==0:
                raise RuntimeError('auxiliary camera in use')
            cap=cv2.VideoCapture(str(AUX),cv2.CAP_V4L2)
            if not cap.isOpened(): raise RuntimeError('open failed')
            for key,val in [(6,cv2.VideoWriter_fourcc(*'MJPG')),(3,2560),(4,720),(5,30),(38,3)]:
                cap.set(key,val)
            next_at=0
            while capture_needed(1, recording):
                if not cap.grab():
                    raise RuntimeError('auxiliary read failed')
                now=time.monotonic()
                if now<next_at: continue
                saving = recording is not None and recording.requested()
                next_at=now+(.043 if faster() else .05 if saving else .085)
                ts=cap.get(cv2.CAP_PROP_POS_MSEC)
                lag=now*1000-ts
                if ts>0 and not 0<=lag<800: raise RuntimeError('invalid auxiliary frame age')
                stamp=time.time_ns()-int(max(0,lag)*1e6 if ts>0 else 0)
                ok,pair=cap.retrieve()
                if not ok or pair.shape[:2]!=(720,2560): raise RuntimeError('aux frame format')
                stamp=wall_stamp(round(ts*1e6))
                latest=(stamp,pair) if stamp and preview_enabled(1, current_task) else None
                if saving:
                    recording.publish(pair,round(ts*1e6))
                if stamp and main_tap is not None and faster():main_tap.publish(stamp,pair)
                last_error=''
            last_error=''
        except Exception as exc:
            latest=None
            if str(exc)!=last_error: print('aux',exc,flush=True)
            last_error=str(exc)
        finally:
            latest = None
            if cap is not None:cap.release()
        if last_error:
            time.sleep(1.5)

def third_camera(recording=None):
    global third_latest
    # Capture independently. Only the preview loop submits frames for inference.
    # Pin the physical USB path, since another camera has the same vendor/product.
    tap = None
    error = None
    while True:
        if not capture_needed(2, recording):
            time.sleep(.10)
            continue
        cap = None
        try:
            node = THIRD.resolve(strict=True)
            usb = (Path('/sys/class/video4linux')/node.name/'device').resolve().parent
            if [(usb/k).read_text().strip() for k in ('idVendor','idProduct')] != ['15aa','1555']:
                raise RuntimeError('unexpected device on port 1.4.3')
            if subprocess.run(['fuser',str(node)],capture_output=True).returncode != 1:
                raise RuntimeError('third camera busy')
            cap = cv2.VideoCapture(str(THIRD),cv2.CAP_V4L2)
            if not cap.isOpened():
                raise RuntimeError('camera open failed')
            for key,val in [(6,cv2.VideoWriter_fourcc(*'MJPG')),(3,2560),(4,720),(5,30),(38,1)]:
                cap.set(key,val)
            next_at = 0
            while True:
                viewing = preview_enabled(2, current_task)
                saving = recording is not None and recording.requested()
                if not (viewing or saving):
                    break
                if not cap.grab():
                    raise RuntimeError('camera read failed')
                now = time.monotonic()
                if now < next_at:
                    continue
                next_at = now + .043
                ms = cap.get(cv2.CAP_PROP_POS_MSEC)
                lag = now*1000 - ms
                if ms > 0 and not 0 <= lag < 800:
                    continue
                stamp = time.time_ns() - int(lag*1e6 if ms > 0 else 0)
                ok,pair = cap.retrieve()
                if not ok or pair.shape != (720,2560,3):
                    raise RuntimeError('invalid third pair')
                if saving:
                    recording.publish(pair,round(ms*1e6))
                stamp=wall_stamp(round(ms*1e6))
                if stamp is None:
                    third_latest=None
                    continue
                # Recording alone must not start the preview-only fast path,
                # the training tap or additional inference.
                error = None
                if not viewing:
                    third_latest = None
                    continue
                if tap is None:
                    tap = triple.Tap(2)
                tap.publish(stamp,pair)
                third_latest = (stamp,pair)
        except (OSError,RuntimeError,cv2.error) as exc:
            if str(exc) != error:
                error = str(exc)
                print('third camera:',error,flush=True)
        finally:
            third_latest = None
            if cap is not None:
                cap.release()
        if error:
            time.sleep(1.25)


def task_watch():
    global current_task, worker_sample
    op = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    while True:
        try:
            with op.open('http://127.0.0.1:3000/api/perception/state', timeout=.6) as f:
                state = json.load(f)['data']
            task = task_snapshot(state['task'])
            worker_sample = next((row for row in state.get('observations', [])
                                  if row['source']=='stereo' and row['target_type']=='vessel'), None)
            current_task = task
        except Exception:
            current_task = ('unknown', None, 0)
            worker_sample = None
        time.sleep(.2)

class ThirdReview:
    """03 预览专用。原始 L 和 R 转正后分别对应网页右目和左目。"""
    def __init__(self, detector, tracker):
        self.detector = detector
        self.tracker = tracker
        self.reset()

    def reset(self):
        self.tracker.reset()
        self.primary = None
        self.recent = {'left': [], 'right': []}

    def measure(self, eye, hint, deadline):
        # Same primary pass as PreviewDetector.measure, retaining its pre-threshold
        # output for this frame only. ThreeStereo receives only the usual >= .60 hits.
        from small_detector import detect_one, refine
        self.primary = detect_one(self.detector, eye)
        if deadline and time.monotonic_ns() >= deadline:
            return None, False
        return refine(self.detector, eye, self.primary, hint)

    def candidate(self, side, full, seq, stamp):
        from small_detector import overlap
        history = self.recent[side]
        if not full or not .20 <= full['confidence'] <= 1:
            history.clear()
            return None
        if history:
            prev_seq, prev_stamp, prev = history[-1]
            if (seq != prev_seq + 1 or not 0 < stamp - prev_stamp <= 400_000_000
                    or overlap(prev['xyxy'], full['xyxy']) < .60):
                history.clear()
        history.append((seq, stamp, full))
        del history[:-3]
        if full['confidence'] < .60 and len(history) == 3 and max(row[2]['confidence'] for row in history) >= .35:
            return dict(full, display_eye=side, tracking_state='candidate')

    def left_measurement(self, left, stamp):
        from small_detector import detect_one, overlap
        full = detect_one(self.detector, left)
        # Compare both orientations of the same eye in the same frame. A
        # flip must preserve the box tightly. Never add the two scores.
        if (not full or not .10 <= full['confidence'] < .60
                or time.time_ns()-stamp >= 340_000_000):
            return full
        flipped = detect_one(self.detector, cv2.flip(left, 1))
        if not flipped or flipped['confidence'] <= full['confidence']:
            return full
        x1,y1,x2,y2 = flipped['xyxy']
        restored = [left.shape[1]-x2, y1, left.shape[1]-x1, y2]
        if overlap(restored, full['xyxy']) < .85:
            return full
        return dict(flipped, xyxy=restored, source='flip')

    def review(self, other, seq, stamp):
        # Check the other eye only after a miss. Never seed ByteTrack
        # or the next crop from a weak candidate, or from the opposite eye.
        if not 0 <= time.time_ns()-stamp < 370_000_000:
            self.reset()
            return None
        left = cv2.rotate(other, cv2.ROTATE_180)
        full = self.left_measurement(left, stamp)
        strong = full and full['confidence'] >= .60
        hit = self.tracker.update([(full['xyxy'],full['confidence'])] if strong else [], left, stamp/1e6)
        if not 0 <= time.time_ns()-stamp < 400_000_000:
            self.reset()
            return None
        options = (self.candidate('left', full, seq, stamp),
                   self.candidate('right', self.primary, seq, stamp))
        # A flip alone cannot establish a new target from a single frame.
        if strong and hit and (full.get('source')!='flip' or len(self.recent['left'])==3):
            return dict(full, display_eye='left', tracking_state='observed')
        return max(filter(None, options), key=lambda x:x['confidence'], default=None)


# Keep brief task transitions warm, but free the display engine before
# sharing the GPU with a different target. The control worker owns its model.
PREVIEW_IDLE_SECONDS = 15.0


def detect():
    global model_state
    detector = idle_since = None
    try:
        from three_stereo import ThreeStereo
        from stereo_vessel_tracker import VesselTracker
        from fast_preview import PreviewDetector
        path=MODEL/'vessel.engine'
        assert hashlib.sha256(path.read_bytes()).hexdigest()==json.loads((MODEL/'engine_check.json').read_text())['engine_sha256']
        mux=third_mux=review=None
        trackers=[VesselTracker() for _ in CHANNELS]
        epoch=None
        filters=[PreviewContinuity() for _ in CHANNELS]
        seen=[0 for _ in CHANNELS]

        def reset(k):
            trackers[k].reset()
            filters[k].reset()
            results[k]=None
            if mux:
                (third_mux if k==2 else mux).history.pop((k,'L'),None)
                if k==2: review.reset()

        while True:
            if epoch!=current_task:
                epoch=current_task
                for i in CHANNELS:
                    reset(i)
                    seen[i]=0
                    # ManualPreview restarts producer counters at 1. A warm engine
                    # must not compare them with the previous vessel task's sequence.
                    if mux is not None:
                        (third_mux if i==2 else mux).last[i]=-1
            if not preview_enabled(1,epoch):
                model_state='paused'
                if detector is not None:
                    now = time.monotonic()
                    if idle_since is None:
                        idle_since = now
                    if epoch[0] not in (None, 'unknown') or now - idle_since >= PREVIEW_IDLE_SECONDS:
                        detector.close()
                        detector = mux = third_mux = review = engine = None
                time.sleep(.05)
                continue
            idle_since = None
            if detector is None:
                model_state='loading'
                detector=PreviewDetector(path)
                detector.validate()
                mux=ThreeStereo(detector,'L')
                review=ThirdReview(detector, VesselTracker())
                third_mux=ThreeStereo(review,'L')
            model_state='ready'
            for k in CHANNELS:
                if epoch != current_task:
                    break
                sample=queue[k]
                if sample is None or not preview_enabled(k,epoch) or sample[0] < epoch[2]:
                    if seen[k]:
                        reset(k)
                        seen[k]=0
                    continue
                if sample[0]<=seen[k]:continue
                stamp,pair,seq=sample
                if seen[k] and stamp-seen[k]>500_000_000:
                    reset(k)
                seen[k]=stamp
                age=time.time_ns()-stamp
                if not 0<=age<370_000_000:
                    filters[k].reset()
                    if k==2: review.reset()
                    results[k]=(stamp,'expired',None,epoch)
                    continue
                eye=cv2.rotate(pair[:,:pair.shape[1]//2],cv2.ROTATE_180)
                if eye.shape[:2]!=(720,1280):eye=cv2.resize(eye,(1280,720))
                # 原始左半幅优先。03 仅在本帧未出框时转正并复核另一眼。
                right=pair[:,pair.shape[1]//2:]
                if right.shape[:2]!=(720,1280):right=cv2.resize(right,(1280,720))
                engine=third_mux if k==2 else mux
                if seq<=engine.last[k]:
                    # Drop a repeated queue item without terminating all three channels.
                    continue
                result=engine.process(k,seq,[eye,right],captured_ns=time.monotonic_ns()-age)
                # ThreeStereo 保留原始框用于下一帧局部复核，平滑后的副本只交给显示层。
                raw=result['L']
                hit=trackers[k].update([(raw['xyxy'],raw['confidence'])] if raw else [],eye,stamp/1e6)
                if result['status']=='expired':
                    filters[k].reset()
                    shown=None
                else:
                    shown=filters[k].update(raw if hit else None, stamp/1e6, trackers[k].track_id)
                status=result['status'] if hit or not raw else 'no_target'
                if k==2:
                    if status=='no_target' and not shown and epoch==current_task:
                        shown=review.review(right,seq,stamp)
                        if shown:
                            status='candidate' if shown['tracking_state']=='candidate' else 'detected'
                    else:
                        review.reset()
                if epoch==current_task and preview_enabled(k,epoch):
                    if shown and raw and shown.get('tracking_state')=='observed' and 'display_eye' not in shown:
                        shown=dict(shown, measured_box=tuple(map(float,raw['xyxy'])), instant_score=float(raw['confidence']))
                    results[k]=(stamp,status,shown,epoch)
            time.sleep(.004)
    except Exception:
        import traceback
        traceback.print_exc()
        model_state='error'
    finally:
        if detector is not None:
            detector.close()

def front():
    try:
        with FRONT.open('rb') as f:
            stamp=os.fstat(f.fileno()).st_mtime_ns
            if not 0 <= time.time_ns()-stamp < 700_000_000: return None
            jpeg=f.read()
            im=cv2.imdecode(np.frombuffer(jpeg,np.uint8),cv2.IMREAD_COLOR)
        if im is not None and im.shape[1]*9==im.shape[0]*32:return stamp,im,jpeg[:256]
    except (OSError,cv2.error):pass

def preview_pending(k,item,task,now_ns):
    if not item or not preview_enabled(k,task) or item[0]<task[2]:
        return False
    hit=results[k]
    return (0<=now_ns-item[0]<370_000_000
            and not (hit and hit[0]==item[0] and hit[3]==task))


def wait_budget(data,task,now_ns):
    remaining=[.40-(now_ns-item[0])/1e9 for k,item in enumerate(data)
               if preview_pending(k,item,task,now_ns)]
    # An older frame reaching its deadline must not cut off the other cameras.
    # Allow time for the alternate eye only while the 03 preview is in flight.
    limit=.27 if len(data)>2 and preview_pending(2,data[2],task,now_ns) else .20
    return min(limit,max(remaining,default=0.))


def view_meta(k,frame,stamp,task,header,hit):
    target,epoch,cutoff=task
    meta={'frame':frame,'ts':stamp//1000000}
    if not preview_enabled(k,task):
        meta['state']='worker' if k==0 else 'paused'
        if k==0 and stamp>=cutoff:
            meta.update(worker_overlay(header,stamp,target,epoch))
            if target in ('vessel','swimmer','swim_cap','face') and 'box' not in meta:
                meta.update(target=target,tracking_state='lost')
    elif stamp>=cutoff and hit and hit[0]==stamp and hit[3]==task:
        _,meta['state'],box,_=hit
        if box:
            coords=[round(x,1) for x in box['xyxy']]
            meta['target']='vessel'
            if k==2 and 'display_eye' in box:
                # Legacy clients assume box is always on the right. Keep the
                # supplemental result separate so they cannot misplace it.
                meta.update(display_eye=box['display_eye'],preview_box=coords)
                if box.get('source')=='flip': meta['review']='flip'
            else:
                meta['box']=coords
            if box['confidence'] is not None:
                meta['score']=float(box['confidence'])
            for field in ('tracking_state','tracking_score','missed_frames','prediction_age_ms'):
                if field in box:meta[field]=box[field]
        elif meta['state']=='no_target':
            meta.update(target='vessel',tracking_state='lost')
    else:
        meta['state']=model_state if model_state!='ready' else 'pending'
    return meta


def main():
    global full_front, main_tap
    from main_vessel_range import MainVesselRange
    from preview_rescue import PreviewRescue
    main_range=MainVesselRange()
    rescue=PreviewRescue(HERE/'main-optics.json',SCRIPTS.parent/'data/calibration/stereo-usb-1280x720.npz')
    ranges=PreviewRanges(SCRIPTS.parent/'data/calibration')
    try:
        main_tap=triple.Tap(1)
        full_front=triple.FullFront(lambda:preview_enabled(0, current_task))
    except OSError as err:
        print("Full frame input unavailable",err,flush=True)
    from manta_preview_manual import ManualPreview
    manual_preview=ManualPreview(sys.modules[__name__])
    main_rec = recording_source('MANTA_STEREO_MAIN_RECORDING_PORT', 18092)
    right_rec = recording_source('MANTA_STEREO_RIGHT_RECORDING_PORT', 18093)
    threading.Thread(target=auxiliary,args=(main_rec,),daemon=True).start()
    threading.Thread(target=third_camera,args=(right_rec,),daemon=True).start()
    for job in (task_watch,detect):threading.Thread(target=job,daemon=True).start()
    seq=[0 for _ in CHANNELS];seen=[0 for _ in CHANNELS]
    last_status=heartbeat=0
    last_task=None
    while True:
        start=time.monotonic()
        task=current_task
        if task != last_task:
            for k in CHANNELS:
                queue[k] = None
                seen[k] = 0
            manual_preview.reset(task)
            last_task = task
        if not preview_enabled(1, task):
            # Reading the points endpoint never starts a camera or a model.
            if start-last_status >= .5:
                last_status = start
                put(OUT,b'[null,null,null]')
                put(RUN/'views.json', json.dumps(dict(at_ms=time.time_ns()//1000000,
                    model=model_state,task=task[0],views=[None]*3)).encode())
            time.sleep(.10)
            continue
        if faster() and start >= heartbeat:
            # FullFront uses the 01 recorder. A missing 03 must not block 01.
            triple.HEART.touch()
            heartbeat = start + .45
        if task[0]=='manual':
            manual_preview.step(start)
            continue
        first=full_front.get() if faster() else None
        data=[first[:2] if first else None,latest,third_latest]
        for k,sample in enumerate(data):
            if sample is not None and (sample[0] < task[2] or not 0<=time.time_ns()-sample[0]<700_000_000):data[k]=None
            if data[k] is None:
                queue[k]=None
            elif data[k][0]>seen[k]:
                seen[k]=data[k][0]
                seq[k]+=1
                queue[k]=(*data[k],seq[k])
        ranges.start(data)
        # 短暂等待本帧推理。超时只显示画面，禁止把其他帧的框贴到这一帧。
        # 三路共用一个引擎，预留本帧局部复核的时间。
        now_ns=time.time_ns()
        deadline=time.monotonic()+wait_budget(data,task,now_ns)
        while model_state=='ready' and task==current_task and time.monotonic()<deadline:
            if not any(preview_pending(k,item,task,now_ns) for k,item in enumerate(data)):break
            time.sleep(.002)
        if task!=current_task:continue
        info=[]
        measured=[None]*3
        for k,item in enumerate(data):
            if item is None:
                info.append(None);continue
            stamp,img=item
            hit=results[k]
            meta=view_meta(k,seq[k],stamp,task,first[2] if first else b'',hit)
            box=hit[2] if hit and hit[0]==stamp and hit[3]==task else None
            # 02 使用同帧原始船框。严禁旧的异步视差任务再次写入这帧的水平距离。
            if k==1 and meta.get('state')=='detected' and meta.get('target')=='vessel':
                main_range.annotate(img,stamp,meta,box)
            elif k!=1 and preview_enabled(k,task):
                ranges.annotate(k,stamp,meta,box.get('measured_box') if box else None)
            if box and preview_enabled(k,task):
                measured[k]=box.get('measured_box')
                meta['instant_score']=box.get('instant_score',0.)
            if task[1] is not None:
                meta['task_generation']=task[1][1]
            info.append(meta)
        ranges.finish(info)
        # Secondary matches are local to this display tick and exact source pair.
        if task!=current_task:continue
        rescue_until=time.monotonic()+.055
        for k in (1,2,0):
            if not measured[k] or not data[k] or time.monotonic()>=rescue_until:continue
            stamp,img=data[k]
            rescue.annotate(k,stamp,img,info[k],measured[k],task)
        if task[0] == 'vessel' and 0 in ranges.views:
            info[0] = worker_meta(worker_sample, task, ranges.views[0].probe.baseline)
        if task!=current_task:continue
        # Keep empty slots for missing cameras. These coordinates are display-only.
        try:
            points=packet(info,time.time_ns()//1000000)
            put(OUT,json.dumps(points,separators=(',',':'),allow_nan=False).encode())
        except (OSError,ValueError) as err:
            print('coordinate output',err,flush=True)
        if task[0]=='vessel' and task==current_task:
            try:
                feed=snapshot(task,info,measured,data,rescue,ranges,time.time_ns)
                if feed and task==current_task:
                    put(RUN/'vessel-tracks.json',json.dumps(feed,separators=(',',':'),allow_nan=False).encode())
            except Exception as err:
                if start-last_status>=.5:print('vessel measurements',err,flush=True)
        if start-last_status>=.5:
            last_status=start
            try:put(RUN/'views.json',json.dumps(dict(at_ms=time.time_ns()//1000000,model=model_state,preview_target='vessel' if preview_enabled(1,task) else None,filter='AdaptiveTargetFilter',tracker='ByteTrack',task=task[0],views=info)).encode())
            except OSError:pass
        time.sleep(max(.001,(.076 if faster() else .14)-(time.monotonic()-start)))
if __name__=='__main__':main()

