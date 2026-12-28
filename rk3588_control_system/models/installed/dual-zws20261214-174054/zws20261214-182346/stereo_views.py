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
sys.path.insert(0,str(HERE))
SCRIPTS = MODEL.parents[2]/'scripts'
sys.path.insert(0,str(SCRIPTS))
from capture_clock import wall_stamp
from stereo_preview_continuity import PreviewContinuity
from stereo_existence import ExistenceFilter, log_config
from stereo_worker_overlay import worker_overlay
from stereo_ranges import PreviewRanges
from stereo_points import packet
from vessel_schedule import AutoFeed, AutoFrames, SecondStream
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
model_state = 'paused'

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
    # Capture independently. Automatic inference and manual preview sample this slot.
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

from stereo_vessel_worker import VesselEyeSelector


def near_hull_hint(eye):
    # Only choose a crop scale here. Keep full-frame acquisition on open water.
    # The detector and independent two-eye checks must still pass this frame.
    band=cv2.cvtColor(eye[120:336,280:1000],cv2.COLOR_BGR2GRAY)
    small=cv2.resize(band,(180,54),interpolation=cv2.INTER_AREA)
    means=cv2.blur(small,(31,11))[5:-5,15:-15]
    low,high,_,_=cv2.minMaxLoc(means)
    return low<=48 and high-low>=32


PRIMARY_SHA = '981e430791855385db3c19a3303bfc4a20926b78af6c2e65b1bec099551fa739'
CALIBRATED_SHA = 'b42da89718964d8845554a86c4d158983a40bb57c443daed78efad6b94b05f8e'
CALIBRATED_DIR = MODEL/'calibrated-20261216'


class VesselModels:
    # One TensorRT context per engine per inference thread. Only weights are shared.
    def __init__(self, path, shared=None):
        from fast_preview import PreviewDetector
        self.primary = self.calibrated = None
        try:
            if shared is None:
                prior = CALIBRATED_DIR/'vessel.engine'
                for f, expected in ((path, PRIMARY_SHA), (prior, CALIBRATED_SHA)):
                    if hashlib.sha256(f.read_bytes()).hexdigest() != expected:
                        raise RuntimeError('Wrong vessel engine: '+str(f))
                self.primary = PreviewDetector(path)
                self.calibrated = PreviewDetector(prior)
            else:
                self.primary = PreviewDetector(None,shared.primary)
                self.calibrated = PreviewDetector(None,shared.calibrated)
        except Exception:
            self.close()
            raise

    def validate(self):
        self.primary.validate()
        self.calibrated.validate()

    def close(self):
        try:
            if self.calibrated is not None: self.calibrated.close()
        finally:
            if self.primary is not None: self.primary.close()


class DetectionEye(VesselEyeSelector):
    """Use only the current eye and exposure. Never feed two boxes to the tracker."""
    crop_mode = None
    manual = False
    channel = None

    def __init__(self, detector):
        super().__init__()
        self.detector = detector

    def measure(self, eye, hint, deadline):
        from small_detector import detect_one
        self.frame_sha = CALIBRATED_SHA
        if self.crop_mode:
            from manta_side_marks import crop_hit
            return crop_hit(self.detector.calibrated, eye, self.crop_mode), False
        primary = self.detector.primary, PRIMARY_SHA
        calibrated = self.detector.calibrated, CALIBRATED_SHA
        choices = (calibrated, primary)
        if self.manual:
            choices = (calibrated,)
        weak = None
        for index,(net,sha) in enumerate(choices):
            # Leave 150 ms for the second inference, tracking and same-frame stereo.
            if index and deadline is not None and time.monotonic_ns() + 150_000_000 >= deadline:
                break
            hit = detect_one(net,eye)
            if not index:
                weak = hit
            if hit and hit['confidence'] >= .60:
                # Do not displace the next eye with a second-pass box that
                # cannot support the patch-based range measurement.
                if index:
                    x,y,r,b = hit['xyxy']
                    if min(x,y,1279-r,719-b) < 2 or r-x < 44 or b-y < 24:
                        continue
                self.frame_sha = sha
                return dict(hit,source='full'), bool(index)
        # A weak current detection only selects the window. Do not replace a
        # full-frame detection, consume an old box or delay an expiring pair.
        if (not self.manual and self.channel in (1,2) and weak and .06 <= weak['confidence'] < .60
                and (deadline is None or time.monotonic_ns() + 150_000_000 < deadline)):
            from small_detector import overlap
            x,y,r,b = weak['xyxy']
            cx,cy = (x+r)/2,(y+b)/2
            main = self.channel == 1
            if (22 <= r-x <= (120 if main else 260) and 14 <= b-y <= (80 if main else 135)
                    and abs(cy-(220 if main else 360)) <= 65):
                side = 512 if main else 640
                left = max(0,min(1280-side,round(cx-side/2)))
                top = max(0,min(720-side,round(cy-side/2)))
                crop = detect_one(self.detector.calibrated,eye[top:top+side,left:left+side])
                if crop and .60 <= crop['confidence'] <= 1:
                    l,t,u,v = crop['xyxy']
                    restored = [l+left,t+top,u+left,v+top]
                    if (min(l,t,side-u,side-v) >= 2 and u-l >= 22 and v-t >= 14
                            and abs((t+v)/2+top-(220 if main else 360)) <= 65
                            and overlap(weak['xyxy'],restored) >= .45):
                        self.frame_sha = CALIBRATED_SHA
                        return dict(crop,xyxy=restored,source='crop'), True
        return None, False


def pair_budget(stamp):
    # Reserve 150 ms before the existing 350 ms range-start limit.
    return 0 <= time.time_ns()-stamp < 200_000_000


def paired_reference_box(source, counterpart, k):
    """Accept two current-frame boxes when their geometry agrees."""
    if k not in (1, 2) or not source or not counterpart:
        return None
    a, b = source.get('xyxy'), counterpart.get('xyxy')
    if (len(a or ()) != 4 or len(b or ()) != 4
            or not .60 <= source.get('confidence', 0) <= 1
            or not .60 <= counterpart.get('confidence', 0) <= 1):
        return None
    ax, ay, ar, ab = map(float, a)
    bx, by, br, bb = map(float, b)
    if not (2 <= ax < ar <= 1277 and 2 <= ay < ab <= 717
            and 2 <= bx < br <= 1277 and 2 <= by < bb <= 717):
        return None
    # Bounds on upright box centres are only a correspondence check. Range
    # is still measured using reciprocal pixels in the original exposure.
    from manta_preview_xy import coeff, bearing, BASE
    wh = min(ar-ax, br-bx), min(ab-ay, bb-by)
    if wh[0] < 22 or wh[1] < 14 or wh[0] < .60*max(ar-ax,br-bx) or wh[1] < .60*max(ab-ay,bb-by):
        return None
    cx,cy = (bx+br)/2,(by+bb)/2
    dy = cy-(ay+ab)/2
    if abs(dy-(-16.9 if k==1 else -2.5)) > max(5.5,min(9.,.12*wh[1])):
        return None
    c0,c1,c2,scale = coeff[k]
    u = (cx-640.)/640.
    d = (ax+ar)*.5-cx-(c0+c1*u+c2*u*u)
    slope = bearing(k,cx+.25,cy)-bearing(k,cx-.25,cy)
    if slope <= 0:
        return None
    gain = .5*BASE[k]*scale*np.cos(bearing(k,cx,cy))/slope
    # Detection boundaries jitter. Never use this interval to accept depth.
    tolerance = min(14.,.10*wh[0])
    if not gain/6.5-tolerance <= d <= gain/.45+tolerance:
        return None
    iw = max(0., min(ar, br) - max(ax, bx))
    ih = max(0., min(ab, bb) - max(ay, by))
    inter = iw * ih
    union = (ar - ax) * (ab - ay) + (br - bx) * (bb - by) - inter
    if inter / max(union, 1e-6) < .15:
        return None
    distance = np.hypot((ax + ar - bx - br) * .5,
                        (ay + ab - by - bb) * .5)
    if distance > max(50., .75 * max(ar - ax, ab - ay, br - bx, bb - by)):
        return None
    return list(map(float, b))


def reference_box(k, pair, box, score, from_right=True):
    """Find the same-frame box in the other sensor. Keep optics in A,B order."""
    from manta_preview_xy import peak, coeff
    if not .60 <= score <= 1 or k not in (0, 1, 2) or pair.shape[:2] != (720, 2560):
        return None
    l,t,r,b = box
    if not (2 <= l < r <= 1277 and 2 <= t < b <= 717 and r-l >= 22 and b-t >= 14):
        return None
    # Each sensor is mounted upside down. In raw pixels dy is B minus A.
    x, y = round(1279-(l+r)/2), round(719-(t+b)/2)
    rx, ry = min(66,round(.42*(r-l))), min(40,round(.42*(b-t)))
    dy = (11., -14., -2.5)[k] * (1 if from_right else -1)
    top, stop = max(0,y-ry-32), min(720,y+ry+33)
    a, other = np.hsplit(cv2.cvtColor(pair[top:stop],cv2.COLOR_BGR2GRAY),2)
    if not from_right:
        other,a = a,other
    y -= top
    match = peak(other,a,x,y,rx,ry,dy=round(-dy),wx=175,wy=7)
    if not match:
        return None
    u,v,q,margin = match
    if abs(y-v-dy)>3.5:
        return None
    check = peak(a,other,u,v,rx,ry,dy=round(dy),wx=175,wy=7)
    if not check:
        return None
    # Rotate the measured displacement back into the upright reference frame.
    shifted = (l+x-u,t+y-v,r+x-u,b+y-v)
    # This is an image association, not a range estimate. The normal forward
    # solver still verifies actual feature support, disparity and distance.
    if (min(q,check[2]) < .78 or min(margin,check[3]) < .025
            or np.hypot(check[0]-x,check[1]-y)>1.85):
        return None
    left, top_y, right, bottom = shifted
    if not (2 <= left < right <= 1277 and 2 <= top_y < bottom <= 717):
        return None
    cx, cy = ((left+right)/2, (top_y+bottom)/2) if from_right else ((l+r)/2,(t+b)/2)
    if abs(cy-(220 if k==1 else 360))>65:
        return None
    # Reject non-physical disparity relative to this rig's calibrated zero.
    t = (cx-640.)/640.
    c0,c1,c2,_ = coeff[k]
    if (u-x if from_right else x-u) <= c0+c1*t+c2*t*t:
        return None
    return shifted


# Keep brief task transitions warm, but free the display engine before
# sharing the GPU with a different target. The control worker owns its model.
PREVIEW_IDLE_SECONDS = 15.0


def detect(auto, feed):
    global model_state
    detector = idle_since = second = None
    lanes = trackers = lab = None
    epoch = failed_epoch = None

    def release_second():
        nonlocal second
        if second:
            owner,second = second,None
            owner.close()
            lanes[2].detect.detector = detector

    def release_preview():
        # The secondary context borrows the engine. Drain its thread first.
        nonlocal detector, lanes, trackers, lab
        try:
            release_second()
        finally:
            lanes = trackers = None
            old_lab, lab = lab, None
            owner, detector = detector, None
            try:
                if old_lab is not None:
                    old_lab.workers.shutdown(wait=True)
            finally:
                if owner is not None:
                    owner.close()

    try:
        filters=[PreviewContinuity() for _ in CHANNELS]
        existence=[ExistenceFilter() for _ in CHANNELS]
        seen=[0 for _ in CHANNELS]
        marked_until=[0 for _ in CHANNELS]
        marker_track=[None for _ in CHANNELS]

        def reset_track(k):
            marked_until[k]=0
            marker_track[k]=None
            if trackers is not None:
                trackers[k].reset()
            filters[k].reset()
            existence[k].reset()
            results[k]=None
            if lanes:
                lanes[k].history.pop((k,'L'),None)

        def reset(k):
            reset_track(k)
            if lanes:
                lanes[k].detect.reset()

        def process(epoch,k,sample):
            if epoch != current_task:
                return
            if sample is None or not preview_enabled(k,epoch) or sample[0] < epoch[2]:
                if seen[k]:
                    reset(k)
                    seen[k]=0
                return
            if sample[0]<=seen[k]:return
            stamp,pair,seq=sample
            if seen[k] and stamp-seen[k]>500_000_000:
                reset(k)
                if epoch[0]=='manual' and k==1:
                    lab.reset(epoch)
            seen[k]=stamp
            age=time.time_ns()-stamp
            if not 0<=age<370_000_000:
                filters[k].reset()
                results[k]=(stamp,'expired',None,epoch)
                if epoch[0]=='vessel':
                    feed.submit(epoch,k,(stamp,pair),dict(state='expired'),None)
                frame_log.infer(epoch,k,stamp,seq,'expired','not_run',None,None,None,None,current_task,
                                existence[k].skip('expired'))
                return
            engine=lanes[k]
            if seq<=engine.last[k]:
                frame_log.infer(epoch,k,stamp,seq,'duplicate','not_run',None,None,None,None,current_task,
                                existence[k].skip('duplicate'))
                # Drop a repeated queue item without terminating all three channels.
                return
            selector = engine.detect
            if not (epoch[0]=='manual' and k in (0,1)) and selector.select(stamp):
                reset_track(k)
                frame_log.view('eye_switch',epoch,k,stamp,seq=seq,
                               detection_eye='raw_R' if selector.other else 'raw_L')
            other = selector.other
            if epoch[0]=='manual' and k in (0,1):
                engine.last[k]=seq
                start=time.monotonic_ns()
                try:
                    algorithm=left if k==0 else lab
                    state,info=algorithm.process(detector.calibrated,epoch,k,stamp,pair,selector,reference_box)
                    diag=algorithm.info
                    if info and diag.get('method') and info.get('lab_method')=='paired_marks':
                        info['lab_method']=diag['method']
                    # Log per-exposure evidence before any display caching or multi-camera fusion.
                    frame_log.view('manual_dynamic01' if k==0 else 'manual_dynamic02',epoch,k,stamp,seq=seq,
                                   release=LEFT_RELEASE if k==0 else RELEASE,
                                   estimated=bool(diag.get('estimated')),box=diag.get('box'),
                                   local_range_m=((info or {}).get('lab_xy') or {}).get('local_range_m'),
                                   status=state,raw=bool(diag.get('raw')),
                                   paired=bool(diag.get('paired') and state in ('candidate','detected')),
                                   method=diag.get('method'),source_method=diag.get('source'),
                                   reason=(info or {}).get('lab_reason') or diag.get('reject') or state,
                                   inference_ms=round((time.monotonic_ns()-start)/1e6,3),
                                   has_xy=bool(state=='detected' and info and info.get('lab_xy')))
                except Exception:
                    frame_log.infer(epoch,k,stamp,seq,'inference_failed','error',None,None,None,
                                    start,current_task,existence[k].skip('inference_failed'))
                    raise
                if epoch==current_task:
                    # A pending 01 confirmation has a reason but no observed bounding box.
                    if k==0 and info and 'xyxy' not in info:info=None
                    results[k]=(stamp,state,info,epoch)
                return
            from small_detector import upright_eye
            half = pair.shape[1]//2
            selected = pair[:,half:] if other else pair[:,:half]
            eye = upright_eye(selected)
            if eye.shape[:2]!=(720,1280):eye=cv2.resize(eye,(1280,720))
            # ThreeStereo is L-only. Its inactive slot is never inferred.
            right = pair[:,:half] if other else pair[:,half:]
            if right.shape[:2]!=(720,1280):right=cv2.resize(right,(1280,720))
            manual_side = epoch[0]=='manual' and k in (0,2)
            selector.channel = k
            selector.manual = manual_side
            selector.crop_mode = None
            # A new left-eye frame only. Never interrupt a normal active track.
            # marked_until on lane 02 selects image scale only, never position.
            near_crop = (epoch[0]=='vessel' and k==1 and not other and
                         ((selector.misses==1 and trackers[k].track_id is None and near_hull_hint(eye))
                          or stamp < marked_until[k]))
            if near_crop:
                selector.crop_mode = (800,0,0,True)
            if manual_side:
                import manta_side_marks as marks
                if k in marks.PROFILES and (selector.misses==1 or stamp < marked_until[k]):
                    selector.crop_mode = marks.PROFILES[k]['crops'][int(other)]
            log_start=time.monotonic_ns()
            try:
                result=engine.process(k,seq,[eye,right],captured_ns=time.monotonic_ns()-age)
            except Exception:
                frame_log.infer(epoch,k,stamp,seq,'inference_failed','error',None,None,None,log_start,current_task,
                                existence[k].skip('inference_failed'))
                raise
            # Track in the selected eye only. No Kalman or Bayes state crosses eyes.
            raw=result['L']
            marked = None
            if manual_side and raw and k in marks.PROFILES and pair.shape==(720,2560,3):
                if 0 <= time.time_ns()-stamp <= 350_000_000:
                    mate_eye = cv2.flip(right,-1)
                    eyes = (mate_eye, eye) if other else (eye, mate_eye)
                    marked = marks.match(k, eyes, raw['xyxy'], other)
                if selector.crop_mode and marked:
                    marked_until[k] = stamp + 450_000_000
            near = None
            if near_crop and raw and pair.shape==(720,2560,3) and result['status']=='detected':
                from manta_preview_xy import near02
                if 0 <= time.time_ns()-stamp <= 350_000_000:
                    near = near02(cv2.cvtColor(pair,cv2.COLOR_BGR2GRAY),0,raw)
                if near and 0 <= time.time_ns()-stamp <= 350_000_000:
                    near['frame']=str(stamp)
                    raw = result['L'] = dict(raw,source='near02')
                    marked_until[k]=stamp+350_000_000
                else:
                    near=None
            if near_crop and near is None:
                marked_until[k]=0
            if selector.crop_mode and not (marked or near):
                # A crop is allowed only for a new, verified binocular marker pair.
                raw = result['L'] = None
                if result['status']=='detected':
                    result['status']='no_target'
            hit=trackers[k].update([(raw['xyxy'],raw['confidence'])] if raw else [],eye,stamp/1e6)
            if result['status']=='expired':
                filters[k].reset()
                shown=None
            else:
                shown=filters[k].update(raw if hit else None, stamp/1e6, trackers[k].track_id)
            status=result['status'] if hit or not raw else 'no_target'
            # Only observed, current-frame hits can qualify for measurement.
            observed=bool(status=='detected' and hit and shown and raw
                          and shown.get('tracking_state')=='observed' and 'display_eye' not in shown)
            if epoch!=current_task:
                bayes=existence[k].skip('task_changed')
            elif status=='expired' or not 0<=time.time_ns()-stamp<400_000_000:
                bayes=existence[k].skip('expired')
                status,shown='expired',None
            else:
                selector.record(result['status'])
                bayes=existence[k].update(stamp/1e6,trackers[k].track_id,observed)
            if observed and shown and not bayes['accepted']:
                status='candidate'
                shown=dict(shown,tracking_state='candidate')
            measured = None
            if bayes['accepted']:
                measured = tuple(map(float,raw['xyxy']))
                if marked:
                    marker_track[k] = (trackers[k].track_id, stamp)
                    if other:
                        measured = marked[0]
                    shown = dict(shown, lab_xy=marked[1], lab_method='side_paired_marks',
                                 lab_reason='measured')
                elif (manual_side and marker_track[k] is not None
                      and marker_track[k][0] == trackers[k].track_id
                      and 0 < stamp-marker_track[k][1] <= 450_000_000):
                    # Do not hand one weak frame to the uncorrected depth worker.
                    # The detection stays visible. Never reuse an old coordinate.
                    measured = None
                    shown = dict(shown, lab_reason='marker_gap')
                elif other:
                    measured = reference_box(k,pair,measured,raw['confidence'])
                    if (measured is None and epoch[0]=='vessel' and k in (1,2)
                            and pair.shape == (720,2560,3) and pair_budget(stamp)):
                        from small_detector import detect_one
                        counterpart_eye = upright_eye(right)
                        counterpart = detect_one(selector.detector.calibrated, counterpart_eye)
                        if counterpart and 0 <= time.time_ns()-stamp <= 350_000_000:
                            paired = paired_reference_box(raw, counterpart, k)
                            if paired is not None:
                                measured = paired
                                shown = dict(shown, pair_method='paired_detector')
                if measured is not None:
                    shown = dict(shown, measured_box=measured, instant_score=float(raw['confidence']),
                                 camera_track=str(trackers[k].track_id), engine_sha=selector.frame_sha)
            if shown:
                shown = dict(shown,bayes=bayes,detection_eye='raw_R' if other else 'raw_L')
            if epoch[0]=='vessel' and epoch==current_task:
                meta = view_meta(k,seq,stamp,epoch,b'',(stamp,status,shown,epoch))
                meta['bayes'] = bayes
                if measured is not None and near is not None:
                    meta['near02'] = near
                if measured is not None:
                    meta.update(instant_score=float(raw['confidence']), engine_sha=selector.frame_sha,
                                camera_track=str(trackers[k].track_id))
                feed.submit(epoch,k,(stamp,pair),meta,measured)
            if epoch==current_task and preview_enabled(k,epoch):
                results[k]=(stamp,status,shown,epoch)
                if epoch[0]=='vessel':
                    auto.display[k] = (stamp,pair,seq,results[k])
            frame_log.infer(epoch,k,stamp,seq,status,result['status'],raw,shown,
                            trackers[k].track_id,log_start,current_task,bayes)

        def dispatch(task,k):
            if task!=current_task:
                return
            sample = auto.take(k,latest if k==1 else third_latest)
            if sample is not None:
                frame_log.view('submitted',task,k,sample[0],seq=sample[2])
                process(task,k,sample)

        configure = False
        while not feed.closed:
            if epoch!=current_task:
                # Drain 03 before resetting its tracker or sharing the main context again.
                release_second()
                epoch=current_task
                configure = True
                auto.reset(epoch)
                feed.reset(None if epoch==failed_epoch else epoch)
                for i in CHANNELS:
                    reset(i)
                    seen[i]=0
                    # ManualPreview restarts producer counters at 1. A warm engine
                    # must not compare them with the previous vessel task's sequence.
                    if lanes is not None:
                        lanes[i].last[i]=-1
            if not preview_enabled(1,epoch):
                model_state='paused'
                if detector is not None:
                    now = time.monotonic()
                    if idle_since is None:
                        idle_since = now
                    if epoch[0] not in (None, 'unknown') or now - idle_since >= PREVIEW_IDLE_SECONDS:
                        release_preview()
                time.sleep(.05)
                continue
            idle_since = None
            if epoch == failed_epoch:
                # Do not spin on a bad calibration, installation or engine.
                model_state='error'
                time.sleep(.05)
                continue
            if configure:
                model_state='loading'
                try:
                    if detector is None:
                        # ByteTrack imports Ultralytics/Torch. Recording, polling
                        # and non-vessel targets must never load this stack.
                        from three_stereo import ThreeStereo
                        from stereo_vessel_tracker import VesselTracker
                        path=MODEL/'vessel.engine'
                        engine_sha=hashlib.sha256(path.read_bytes()).hexdigest()
                        if engine_sha != json.loads((MODEL/'engine_check.json').read_text())['engine_sha256']:
                            raise RuntimeError('vessel engine mismatch')
                        if feed.closed or epoch != current_task:
                            continue
                        trackers=[VesselTracker() for _ in CHANNELS]
                        if feed.closed or epoch != current_task:
                            release_preview()
                            continue
                        detector=VesselModels(path)
                        if feed.closed or epoch != current_task:
                            release_preview()
                            continue
                        detector.validate()
                        lanes=[ThreeStereo(DetectionEye(detector),'L') for _ in CHANNELS]
                    if feed.closed or epoch != current_task:
                        release_preview()
                        continue
                    if epoch[0]=='manual':
                        if lab is None:
                            from stereo_lab.dynamic02 import DynamicLab, RELEASE
                            lab=DynamicLab(HERE, SCRIPTS)
                            print('MANTA manual 02 DynamicLab',RELEASE,flush=True)
                        lab.reset(epoch)
                        from stereo_lab.dynamic01 import Dynamic01, RELEASE as LEFT_RELEASE
                        left=Dynamic01()
                        left.reset(epoch)
                        print('MANTA manual 01 Dynamic01',LEFT_RELEASE,flush=True)
                except Exception as exc:
                    model_state='error'
                    failed_epoch=epoch
                    feed.reset(None)
                    frame_log.put('preview_init_error',target=epoch[0],identity=epoch[1],
                                  error=type(exc).__name__,detail=str(exc)[:160])
                    print('Preview initialization failed:',exc,file=sys.stderr,flush=True)
                    release_preview()
                    continue
            if configure and epoch[0]=='vessel':
                if os.environ.get('MANTA_VESSEL_GPU_STREAMS','2')=='2':
                    try:
                        second = SecondStream(VesselModels,detector)
                        lanes[2].detect.detector = second.detector
                    except Exception as exc:
                        print('03 context unavailable, using serial inference:',exc,file=sys.stderr,flush=True)
                if feed.closed or epoch != current_task:
                    continue
                if second:
                    second.start(lambda task=epoch:dispatch(task,2))
                frame_log.put('gpu_schedule',streams=2 if second else 1)
            if feed.closed or epoch != current_task:
                continue
            configure = False
            model_state='ready'
            if epoch[0]=='vessel':
                # Independent consumers pull the latest frame only after finishing
                # the previous one. Neither lane queues work for the other.
                if second: second.check()
                dispatch(epoch,1)
                if not second: dispatch(epoch,2)
            else:
                for k in CHANNELS:
                    if epoch!=current_task: break
                    process(epoch,k,queue[k])
            time.sleep(.004)
    except Exception:
        feed.reset(None)
        import traceback
        traceback.print_exc()
        model_state='error'
    finally:
        release_preview()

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
            meta['detection_eye'] = box.get('detection_eye','raw_L')
            if meta['detection_eye']=='raw_R':
                meta['secondary_box'] = coords
                if box.get('measured_box'):
                    meta['box'] = [round(x,1) for x in box['measured_box']]
                else:
                    meta['reference_only'] = True
            else:
                meta['box']=coords
            if box['confidence'] is not None:
                meta['score']=float(box['confidence'])
            for field in ('tracking_state','tracking_score','missed_frames','prediction_age_ms','bayes',
                          'lab_xy','lab_method','lab_reason'):
                if field in box:meta[field]=box[field]
        elif meta['state']=='no_target':
            meta.update(target='vessel',tracking_state='lost')
    else:
        meta['state']=model_state if model_state!='ready' else 'pending'
    return meta


def main():
    global full_front, main_tap, frame_log
    from manta_frame_log import FrameLog
    frame_log = FrameLog('views')
    log_config(frame_log)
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
    auto = AutoFrames()
    matchers = [None] + [PreviewRescue(HERE/'main-optics.json',
        SCRIPTS.parent/'data/calibration/stereo-usb-1280x720.npz') for _ in (1,2)]
    feed = AutoFeed(lambda:current_task,ranges,matchers,
                    lambda payload:put(RUN/'vessel-tracks.json',payload),frame_log)
    feed.start()
    threading.Thread(target=task_watch,daemon=True).start()
    runner=threading.Thread(target=detect,args=(auto,feed),daemon=True)
    runner.start()
    try:
        display(auto,manual_preview,ranges,main_range,rescue)
    finally:
        feed.close()
        runner.join()


def display(auto,manual_preview,ranges,main_range,rescue):
    last_status=heartbeat=0
    last_task=None
    while True:
        start=time.monotonic()
        task=current_task
        if task != last_task:
            for k in CHANNELS:
                queue[k] = None
            manual_preview.reset(task)
            last_task = task
            frame_log.put('task',target=task[0],identity=task[1],since_ns=str(task[2]))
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
        # Display the exact frame that owns each result. Display-only depth
        # never controls when the next TensorRT request can start.
        rows=auto.display.copy()
        rows=[r if r and r[3][3]==task and 0<=time.time_ns()-r[0]<400_000_000 else None for r in rows]
        data=[row[:2] if row else None for row in rows]
        ranges.start(data)
        job=ranges.jobs.get(2)
        if data[2] and job and job[0]==data[2][0]:
            from concurrent.futures import wait
            wait([job[1]],timeout=.035)
        if task!=current_task:continue
        info=[]
        measured=[None]*3
        for k,item in enumerate(data):
            if item is None:
                info.append(None);continue
            stamp,img=item
            hit=rows[k][3]
            meta=view_meta(k,rows[k][2],stamp,task,b'',hit)
            box=hit[2] if hit and hit[0]==stamp and hit[3]==task else None
            # 02 使用同帧原始船框。严禁旧的异步视差任务再次写入这帧的水平距离。
            if k==1 and meta.get('state')=='detected' and meta.get('target')=='vessel':
                # Submit 02 to the same depth pool used by 03.  The two
                # calibrated stereo matches can now overlap on one display tick.
                ranges.annotate_main(img,stamp,meta,box,main_range)
            elif k!=1 and preview_enabled(k,task):
                ranges.annotate(k,stamp,meta,box.get('measured_box') if box else None)
            if box and preview_enabled(k,task):
                measured[k]=box.get('measured_box')
                meta['instant_score']=box.get('instant_score',0.)
                meta['camera_track']=box.get('camera_track')
                meta['engine_sha']=box.get('engine_sha')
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
            points=dict(mode='auto',since_ms=task[2]//1000000,rows=packet(info,time.time_ns()//1000000))
            put(OUT,json.dumps(points,separators=(',',':'),allow_nan=False).encode())
        except (OSError,ValueError) as err:
            print('coordinate output',err,flush=True)
        if start-last_status>=.5:
            last_status=start
            try:put(RUN/'views.json',json.dumps(dict(at_ms=time.time_ns()//1000000,model=model_state,preview_target='vessel' if preview_enabled(1,task) else None,filter='AdaptiveTargetFilter',tracker='ByteTrack',task=task[0],views=info)).encode())
            except OSError:pass
        time.sleep(max(.001,(.076 if faster() else .14)-(time.monotonic()-start)))
if __name__=='__main__':main()

