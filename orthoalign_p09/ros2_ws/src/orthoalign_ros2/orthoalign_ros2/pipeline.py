from pathlib import Path
import json,shutil,subprocess,sys,uuid,re
import numpy as np
from .common import read, require, matrix

def run(root,mode,yolo,dry,x):
    if mode=='replay':
        require(dry and not yolo,'Relecture fournie uniquement sans YOLO et sans USB')
        dest=root/'runs'/('replay_'+uuid.uuid4().hex[:16])
        shutil.copytree(root/'reports/demo',dest)
        return dest
    require(mode in ('demo','live') and (dry or mode=='live'),'Mode non autorisé')
    require(mode!='live' or yolo,'YOLO obligatoire pour les C920')
    args=['--live'] if mode=='live' else ['--example','demo']
    if yolo: args.append('--yolo')
    if not dry: args+=['--prepare-esp32',str(x)]
    p=subprocess.run([sys.executable,'-m','orthoalign_ros2.worker',*args],cwd=root,
                     stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=900)
    match=re.search(r'^Dossier (.+)$',p.stdout,re.M)
    if not match:
        raise RuntimeError(p.stdout[-600:])
    dest=Path(match[1]).resolve()
    require(dest.parent==root/'runs' and (dest/'command.json').is_file(),p.stdout[-500:])
    if p.returncode:
        require(read(dest/'command.json')['action']=='HOLD','Processus interrompu')
    return dest

def snapshot(root,folder,x,dry):
    cmd=read(folder/'command.json')
    pair=read(folder/'pair.json')
    res=read(folder/'result.json')
    require(pair['pair_id']==cmd['pair_id']==res['pair_id'],'Identifiants divergents')
    real=pair['source']=='REAL'
    require(dry or real,'Simulation sur le chemin réel')
    ok=res['status']=='OK' and res['refined_by']=='M3T' and real
    snap=dict(id=folder.name,real=real,valid=ok,x=x,action=cmd['action'],class_id=res.get('class_id'),
              cameras={k:v['B_T_C'] for k,v in pair['views'].items()},calibration=pair['calibration_id'])
    if (folder/'diagnostic.json').exists():
        diag=read(folder/'diagnostic.json')
        cand=read(folder/'candidates.json')
        snap.update(A=diag['B_T_F1'],D=diag['B_T_F2'],P=diag['targets']['B_T_P'],
                    mounts=cand['hypotheses'][0]['mount_deg'],class_id=cand['class_id'])
    if ok: require('A' in snap,'Diagnostic M3T absent')
    return snap,cmd,pair

def images(root,folder,snap,pair):
    import cv2
    from coarse.score import MeshStore
    from geometry import project as gp
    def img(p):
        v=cv2.imread(str(p))
        require(v is not None,'Image absente '+str(p))
        return v
    raw={}
    obs=read(folder/'observations.json') if (folder/'observations.json').exists() else None
    render={}
    if 'A' in snap:
        store=MeshStore(root)
        items=gp.scene_instances(matrix(snap['A']),matrix(snap['D']),*snap['mounts'],
                                 store.bones(snap['class_id']),store.occluders(),ids={'T01':1,'T02':2})
        for it in items:
            if it['role'] in ('Pince_mobile_A','Pince_mobile_B'):
                it['B_T_obj']=matrix(snap['P'])
        render=gp.render_scene(pair['views'],items,convention='opencv' if snap['real'] else 'corner')
    views=[]
    for name,view in pair['views'].items():
        canvas=img(root/view['image'])
        raw[name]=img(folder/(name.lower()+'_raw.png')) if snap['real'] else canvas.copy()
        if obs:
            for i,inst in enumerate(obs['views'][name]['instances']):
                mask=cv2.imread(str(root/inst['mask_png']),0)
                require(mask is not None and mask.shape==canvas.shape[:2],'Dimensions masque')
                col=(225,190,0) if i%2==0 else (0,145,255)
                canvas[mask>0]=canvas[mask>0]*.48+np.asarray(col)*.52
                x,y=map(int,inst['bbox_xyxy_px'][:2])
                cv2.putText(canvas,'ID '+str(inst['class_id']),(x,max(40,y-8)),0,.6,col,2)
        if render:
            for i in [1,2]:
                edge=cv2.findContours(render[name]['silhouettes'][i].astype('uint8'),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
                cv2.drawContours(canvas,edge,-1,(255,255,255),2)
        label=name+' | '+('YOLO' if obs and obs.get('source')=='MODEL' else 'masques fournis')
        if render: label+=' | M3T blanc'
        if not snap['valid']: label+=' | DIAGNOSTIC'
        label+=' | '+snap['action']
        cv2.rectangle(canvas,(0,0),(canvas.shape[1],32),(32,32,32),-1)
        cv2.putText(canvas,label,(9,23),0,.54,(255,255,255),1,cv2.LINE_AA)
        views.append(cv2.resize(canvas,(960,540),interpolation=cv2.INTER_AREA))
    return raw,np.hstack(views)
