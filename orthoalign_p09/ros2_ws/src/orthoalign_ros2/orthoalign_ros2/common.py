"""Shared paths and a local, atomic handoff. No motor command is taken from a topic."""
import contextlib
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import time
import uuid

PREFIX='/orthoalign/'
BASE='base_p09'
FILES=('command.json','proposal_offline.json','result.json','pair.json')
CONFIG=('calibration/rig.yaml','config/limits.yaml','config/carriage.yaml',
        'config/mounts.yaml','config/frames.yaml','config/golden.yaml')

def require(condition,why):
    if not condition:
        raise ValueError(why)

def param(node,key,default):
    return node.declare_parameter(key,default).value

def init(node):
    path=Path(param(node,'project_root',os.getenv('ORTHOALIGN_ROOT',os.getcwd()))).expanduser().resolve()
    require((path/'start.py').is_file() and (path/'tools/send_esp32.py').is_file(),'project_root incorrect')
    sys.path.insert(0,str(path))
    (path/'runs').mkdir(exist_ok=True)
    return path,param(node,'dry_run',True)

def read(p):
    return json.loads(p.read_text(encoding='utf-8'))

def put(p,obj):
    tmp=p.with_name(p.name+'.'+uuid.uuid4().hex)
    tmp.write_text(json.dumps(obj,allow_nan=False,ensure_ascii=False),encoding='utf-8')
    os.replace(tmp,p)

def generation(root):
    p=root/'runs/.ros_epoch'
    return read(p) if p.exists() else ''

def invalidate(root):
    put(root/'runs/.ros_epoch',uuid.uuid4().hex)

@contextlib.contextmanager
def mutex(root):
    with (root/'runs/.ros_lock').open('a') as stream:
        try:
            fcntl.flock(stream,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('Banc occupé')
        yield

def digest(root,folder):
    h=hashlib.sha256()
    for path in [folder/f for f in FILES]+[root/k for k in CONFIG]:
        h.update(hashlib.sha256(path.read_bytes()).digest())
    return h.hexdigest()

def current(root,run):
    require(re.fullmatch('[a-zA-Z0-9_-]{1,90}',run),'Identifiant absent ou incorrect')
    mark=read(root/'runs/.ros_latest')
    require(mark['id']==run and mark['epoch']==generation(root) and mark['epoch'],'Plan remplacé ou invalidé')
    folder=root/'runs'/run
    require(folder.resolve()==folder and not (folder/'command.sent').exists(),'Chemin invalide ou commande déjà tentée')
    require(mark['digest']==digest(root,folder),'Décision ou configuration modifiée')
    return folder

def signatures(cmd,cmdline,result):
    return (cmd['action'],cmdline,cmd['calibration_id'],cmd['s7_current_mm'],result['class_id'])

def read_plan(root,run,wire,allow_expired=False):
    folder=current(root,run)
    doc,proposal,res,pair=[wire.load(folder/p) for p in FILES]
    mx=wire.permit(root,doc)
    x=wire.num(doc['s7_current_mm'])
    require(0<=x<=mx and doc['pair_id']==pair['pair_id']==run and pair['stable'] is True,'Paire ou origine S7 incorrecte')
    rig=wire.load(root/'calibration/rig.yaml')
    require(pair['source']=='REAL' and pair['calibration_id']==doc['calibration_id'] and
            pair['calibration_fingerprint']==rig['fingerprint'],'Paire non calibrée')
    require(proposal.get('status')=='PROPOSAL' and proposal.get('admissible') is True,'Proposition refusée')
    require(all(k in proposal and proposal[k]==doc[k] for k in
                ('pair_id','calibration_id','sequence','action','source','frame','target','units','expires_ns','admissible','reason','advisory')),
            'Proposition différente')
    wire.safe_tree({k:v for k,v in proposal.items() if k!='physical_emission_allowed'})
    wire.safe_tree(res)
    require(res['status']=='OK' and res['source']=='REAL' and res['refined_by']=='M3T' and
            all(doc[k]==res[k] for k in ('pair_id','calibration_id')),'M4 non validé')
    require(doc['boot_id']==wire.boot() and doc['schema_version']=='1.1' and doc['source']=='REAL'
            and doc['status']=='APPROVED' and doc['physical_emission_allowed'] is True,'Plan non autorisé')
    left=doc['expires_ns']-time.monotonic_ns()
    require(type(doc['expires_ns']) is int and left<=2_000_000_000,'Horloge invalide')
    line=wire.translate(doc,mx,x,execute=not allow_expired)
    return doc,signatures(doc,line,res),left

def check_s7(us,mx,x,expected):
    require(950<=us<=1500 and 0<=x<=expected and math.isfinite(mx) and abs(mx-expected)<1e-5
            and abs(us-(1500-550*x/expected))<=1,'Écart S7 ou course incorrecte')

def matrix(data):
    import numpy as np
    a=np.asarray(data,dtype=float)
    require(a.shape==(4,4) and np.isfinite(a).all() and np.allclose(a[3],[0,0,0,1]) and
            np.allclose(a[:3,:3].T@a[:3,:3],np.eye(3),atol=1e-5) and np.linalg.det(a[:3,:3])>0,'Pose invalide')
    return a

def fill_pose(position,rotation,data):
    from scipy.spatial.transform import Rotation
    a=matrix(data)
    position.x,position.y,position.z=map(float,a[:3,3])
    rotation.x,rotation.y,rotation.z,rotation.w=map(float,Rotation.from_matrix(a[:3,:3]).as_quat())
