"""为 Jetson 双目服务设置独立模型目录，只切换启动参数，不覆盖云台的注册表。"""
from pathlib import Path
import os,json,sys,subprocess,hashlib,shutil,time,urllib.request
D=Path(__file__).resolve().parent
ROOT=D.parents[2]
assert ROOT.name=='rk3588_control_system' and D.parent==ROOT/'models/installed'
launcher=ROOT/'scripts/run_stereo_vessel.sh'
backup=D/'run_stereo_vessel.sh.original'
before='e6ebf8fb7e7433e4e5be7fa815461fb2a3b2d116ba0063bd4608a5ad80bbafa1'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
read=lambda p:json.loads(p.read_text())
def write(path,data):
    tmp=path.with_name(path.name+'.tmp')
    tmp.write_bytes(data)
    if path.exists():shutil.copymode(path,tmp)
    tmp.replace(path)
def link(target,dest):
    dest.parent.mkdir(parents=True,exist_ok=True)
    if not dest.is_symlink():dest.symlink_to(target)
    assert dest.resolve()==target.resolve()
def resolve(target='vessel',root=D):
    js="""import {resolveStereoVisualModel as model} from './backend/visual_model_registry.js';
    console.log(JSON.stringify(model(process.argv[1],{projectRoot:process.argv[2]})));"""
    return json.loads(subprocess.check_output(['node','--input-type=module','-e',js,target,str(root)],cwd=ROOT))
def prepare():
    assert sha(launcher)==before
    source=sha(D/'vessel.onnx')
    assert source=='c0a582cf6b2845a940ca5a3342d75fd414d48de21c182dacf91d58b284950b31'
    report=read(D/'engine_check.json')
    assert len(report['samples'])==6 and report['engine_sha256']==sha(D/'vessel.engine')
    assert sum(bool(s['boxes']) for s in report['samples'])==4
    registry=read(ROOT/'models/installed/registry.json')
    for key,entry in registry['models'].items():
        if key!='vessel':
            p=Path(entry['path'])
            assert not p.is_absolute() and '..' not in p.parts
            link(ROOT/p,D/p)
    link(ROOT/'config/visual-models.json',D/'config/visual-models.json')
    link(ROOT/'scripts/models/version-slim-320.onnx',D/'scripts/models/version-slim-320.onnx')
    link(ROOT/'models/pink_cap_v1',D/'models/pink_cap_v1')
    old=registry['models']['vessel']
    assert old['model_id']=='vessel' and old['class_names']==['vessel'] and old['input_size']==[640,640]
    from importlib.metadata import version
    old.update(path='vessel.engine',sha256=report['engine_sha256'],bytes=(D/'vessel.engine').stat().st_size,
        source_sha256=source,precision='fp16',preprocessing='fixed_letterbox',verified=True)
    old['runtime'].update(tensorrt=report['trt'],ultralytics=version('ultralytics'))
    (D/'models/installed').mkdir(parents=True,exist_ok=True)
    write(D/'models/installed/registry.json',json.dumps(registry,indent=2).encode())
    for target in ['swimmer','swim_cap','face','vessel']:
        a,b=resolve(target,ROOT),resolve(target)
        assert a['available']==b['available'] and a['modelId']==b['modelId']
        if target!='vessel' and a['available']:assert Path(a['path']).resolve()==Path(b['path']).resolve()
        if target=='vessel':
            assert b['available'] and b['path']==str(D/'vessel.engine') and b['format']=='engine'
            print('stereo',b,'global',a['path'])
    if not backup.exists():shutil.copy2(launcher,backup)
    assert sha(backup)==before and backup.read_bytes().count(b'--model-root "$root"')==1
    write(D/'run_stereo_vessel.sh.staged',backup.read_bytes().replace(b'--model-root "$root"',('--model-root "$root/'+str(D.relative_to(ROOT))+'"').encode()))
    subprocess.run(['bash','-n',str(D/'run_stereo_vessel.sh.staged')],check=True)
def require_idle():
    req=urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with req.open('http://127.0.0.1:3000/api/perception/task',timeout=3) as f:reply=json.load(f)
    assert reply['success'] and reply['data']['target_type'] is None and not reply['data']['owners'], 'active visual task'
def activate(undo=False):
    assert sha(backup)==before
    src,dst=(backup,D/'run_stereo_vessel.sh.staged')
    if undo:src,dst=dst,src
    else:
        assert read(D/'acceptance.json')['engine_sha256']==sha(D/'vessel.engine')
        assert resolve()['path']==str(D/'vessel.engine')
    require_idle()
    assert sha(launcher)==sha(src)
    write(launcher,dst.read_bytes())
    print('launcher',sha(launcher))
if __name__=='__main__':
    {'prepare':prepare,'activate':activate,'rollback':lambda:activate(True)}[sys.argv[1]]()

