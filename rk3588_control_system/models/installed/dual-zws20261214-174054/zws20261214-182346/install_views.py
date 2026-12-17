from pathlib import Path
import os, shutil, subprocess, json, hashlib, urllib.request, sys
D=Path(__file__).resolve().parent
R=D.parents[3]
assert R.name=='rk3588_control_system' and D.parent.name.startswith('dual-zws')
P=R/'scripts/run_stereo_vessel.sh'
files=[(R/'frontend/mobile-preview-kimi-k26.html','734675d70dc233d9cb1d1ca09a6a519ea1088f958bcd65f7affe6cf4464f8093'),(R/'frontend/js/stereo-depth-readout.js','a496c8ff586bf00022f51c7d55959f28d47100e9be46de5bb1c85b114d42ce84'),(P,'61118ac7f86b3c747c937c1fb2a2cab9e4c07cd0c08923d8d06f19292f14c1cc')]
def write(p,data):
    tmp=p.with_name(p.name+'.dual-tmp')
    tmp.write_bytes(data)
    if p.exists():shutil.copymode(p,tmp)
    tmp.replace(p)
def idle():
    op=urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with op.open('http://127.0.0.1:3000/api/perception/task',timeout=3) as f:task=json.load(f)['data']
    assert not task['target_type'] and not task['owners']
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
if sys.argv[1]=='prepare':
    for f,h in files:
        assert sha(f)==h,f
        if not (D/('original-'+f.name)).exists():shutil.copy2(f,D/('original-'+f.name))
        assert sha(D/('original-'+f.name))==h
    s=P.read_text()
    assert s.count('stereo-preview.jpg')==1
    write(D/P.name,s.replace('stereo-preview.jpg','stereo-front.jpg').encode())
    subprocess.run(['bash','-n',str(D/P.name)],check=True)
    subprocess.run(['node','--check',str(D/files[1][0].name)],check=True)
    print('backups checked')
elif sys.argv[1]=='publish':
    idle()
    for f,h in files:assert sha(f)==h
    for f,h in reversed(files):write(f,(D/f.name).read_bytes())
elif sys.argv[1]=='rollback':
    idle()
    for f,h in files:
        assert sha(D/('original-'+f.name))==h and sha(f)==sha(D/f.name)
    for f,h in files:write(f,(D/('original-'+f.name)).read_bytes())

