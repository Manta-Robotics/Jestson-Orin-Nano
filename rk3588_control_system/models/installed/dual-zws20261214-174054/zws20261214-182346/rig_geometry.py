"""Optional measured 3-D branch. Input is raw sensor-1 / sensor-2 correspondences.
The legacy planar estimates are never substituted for a failed triangulation.
"""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
CAL = HERE.parents[3] / 'data' / 'calibration'


def load():
    data = (CAL / 'stereo-rig.json').read_bytes()
    cfg = json.loads(data)
    if cfg['mode'] == 'reference':
        return None, None
    main = HERE / 'main-optics.json'
    side = CAL / 'stereo-usb-1280x720.npz'
    for key, file in [('main', main), ('side', side)]:
        if hashlib.sha256(file.read_bytes()).hexdigest() != cfg['optics'][key]['sha256']:
            raise ValueError('optical version mismatch')
    m = json.loads(main.read_bytes())['matrices']
    center = tuple(np.asarray(m[key], np.float64) for key in ('K1','D1','K2','D2','R','T'))
    with np.load(side, allow_pickle=False) as f:
        flank = tuple(f[key] for key in ('kl','dl','kr','dr','r')) + (f['t']*.001,)
    return hashlib.sha256(data).hexdigest(), (flank, center, flank)


try:
    VERSION, PROFILES = load()
except (OSError, ValueError, KeyError, TypeError) as error:
    print('Measured rig unavailable', error, flush=True)
    VERSION, PROFILES = None, None


def triangulate(profile, fisheye, points):
    if not points or len(points)<5:
        return None
    kl, dl, kr, dr, rotation, translation = profile
    a = np.asarray(points, np.float64)
    if a.ndim != 2 or a.shape[1]<4 or not np.isfinite(a[:,:4]).all():
        return None
    def rays(uv, k, d):
        uv = uv.copy().reshape(-1,1,2)
        if fisheye:
            return cv2.fisheye.undistortPoints(uv,k,d)[:,0,:]
        return cv2.undistortPointsIter(uv,k,d,None,None,(3,40,1e-8))[:,0,:]
    # R,T map the first raw sensor to the second. Both projection matrices
    # operate on undistorted normalized rays, directly in metres.
    l, r = rays(a[:,:2],kl,dl), rays(a[:,2:4],kr,dr)
    p = cv2.triangulatePoints(np.eye(3,4), np.c_[rotation,translation.reshape(3)],
                              l.T.copy(), r.T.copy()).T
    good = np.isfinite(p).all(axis=1) & (np.abs(p[:,3])>1e-8)
    xyz = p[good,:3]/p[good,3:]
    if len(xyz)<5:
        return None
    other = xyz @ rotation.T + translation.reshape(3)
    def error_mapped(x,k,d,uv):
        fn = cv2.fisheye.projectPoints if fisheye else cv2.projectPoints
        actual=fn(x.reshape(-1,1,3),np.zeros(3),np.zeros(3),k,d)[0].reshape(-1,2)
        return np.linalg.norm(actual-uv,axis=1)
    ok = ((xyz[:,2]>.20) & (other[:,2]>.20) & (np.linalg.norm(xyz,axis=1)<=6.5)
          & (error_mapped(xyz,kl,dl,a[good,:2])<=2)
          & (error_mapped(other,kr,dr,a[good,2:4])<=2))
    xyz = xyz[ok]
    if len(xyz)<5:
        return None
    z = np.median(xyz[:,2])
    xyz = xyz[np.abs(xyz[:,2]-z)<=max(.08,.08*z)]
    if len(xyz)<max(5,.65*len(points)):
        return None
    return np.median(xyz,axis=0).tolist()


def optical_sample(k, corr, alt):
    if not VERSION:
        return None
    try:
        for pts in ((corr or {}).get('pts'), (alt or {}).get('points')):
            xyz = triangulate(PROFILES[k],k!=1,pts)
            if xyz is not None:
                return {'xyz_camera_m':xyz, 'rig_sha256':VERSION}
    except (cv2.error, ValueError, TypeError, ArithmeticError):
        return None
    return None
