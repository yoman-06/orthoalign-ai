"""Mesure seule par défaut. Préparation et confirmation USB explicites sur banc qualifié."""
import argparse
import json
import os
import time
import uuid
from pathlib import Path

import jsonschema
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from calibration import capture_lock as cap, rig_to_base as rb
from coarse import search
from control import admissibility as adm, targets, refinement, split
from geometry import project
from tools import run_yolo

ROOT = Path(__file__).resolve().parent
VIEWS = ('Top', 'Side')


def check(name, data):
    schema = rb.load_doc(ROOT / 'schemas' / (name+'.schema.json'))
    jsonschema.Draft202012Validator(schema).validate(rb._jsonable(data))


def capture(run_id):
    rig = rb.load_rig()
    cfg = cap.load_config(ROOT/'calibration/capture.json')
    streams = {}
    try:
        for v, device, serial in [('Top',cfg.top_device,cfg.top_serial),('Side',cfg.side_device,cfg.side_serial)]:
            camera = rig.doc['cameras'][v]
            if not device or camera['camera_id'] != device or camera.get('ambiguous'):
                raise ValueError(f'{v} : vérifier identifiant et calibration')
            if list(camera['size_px']) != [cfg.width,cfg.height]:
                raise ValueError(f'{v} : résolution différente de la calibration')
            node = cap.resolve_stable_device(device,serial)['device']
            if any(os.path.realpath(node)==os.path.realpath(s.device) for s in streams.values()):
                raise ValueError('Même caméra sélectionnée deux fois')
            stream = cap.OpenCVV4L2Source(node,cfg)
            stream.device = node
            streams[v] = stream
            if not cap.lock_controls(node,cfg.controls)['locked_ok']:
                raise ValueError(f'{v} : contrôles non verrouillés')
        pair = cap.acquire_pair(streams['Top'],streams['Side'],cfg)
        return rb.write_pair(rig,run_id,{v:pair[v.lower()].image for v in VIEWS},
                             {v:pair[v.lower()].t_ns for v in VIEWS},stable=True,source='REAL')
    finally:
        for stream in streams.values():
            stream.cap.release()


def rejected(pair, reason, cid=None):
    base = dict(schema_version='1.0',pair_id=pair['pair_id'],calibration_id=pair['calibration_id'],
                source=pair['source'],class_id=cid,refined_by='NONE_PASSTHROUGH',status='REJECTED',
                initial=None,refined=None,residual_px=None,observability=None,reason=reason,
                B_T_P=None,B_T_P_star=None,delta_t_B_m=None,delta_R_B=None)
    return base, adm.hold_command(pair['pair_id'],pair['calibration_id'],pair['source'],1,time.monotonic_ns(),reason)


def evaluate(folder,pair,obs,candidates,s7=None):
    cid = candidates['class_id']
    reasons = list(candidates['reason'])
    syn = pair['source']=='SYN'
    if candidates['status'] != 'OK':
        reasons.insert(0,candidates['status'])
        if not syn or not candidates['hypotheses'] or candidates['status'] != 'HOLD':
            return rejected(pair,', '.join(reasons),cid)
        print('HOLD conservé. Raffinement synthétique pour diagnostic uniquement.')
    if pair.get('provenance',{}).get('level')=='fast':
        return rejected(pair,'Masques fast sans RGB exploitable par M3T',cid)
    h = candidates['hypotheses'][0]
    r2 = h['mount_deg'][1]
    if syn:
        mount = project.M2_matrix(np.radians(r2))
    else:
        mounts = rb.load_doc(ROOT/'config/mounts.yaml')['real']['M2_per_reproducible_mount_and_class']
        value = (mounts or {}).get(targets.CLASS_NAMES[cid],{}).get(str(r2))
        if value is None:
            return rejected(pair,'M2 réel absent pour cette classe et ce montage',cid)
        mount = rb.validate_se3(value,'M2')
    print('M4 · Recalage RGB M3T sur les deux vues',flush=True)
    refined = refinement.run_native(folder,pair,cid,h,mount)
    A,D = refined[:2]
    quality, est = refinement.assess(pair,obs,candidates,refined)
    if quality < h['score']:
        reasons.append('Baisse du score après recalage')
    reasons.extend(adm.gate_estimate(est,adm.Gates()))
    info = dict(initial_score=h['score'],final_score=quality,B_T_F1=A,B_T_F2=D,metrics=est,
                observability=adm.observability(est['H'],adm.Gates()),source=pair['source'])
    if syn:
        # La référence de démo compare les origines à la pose historique, sans jeu clinique.
        G = np.array(rb.load_doc(ROOT/'config/golden.yaml')['legacy_reference_F1_T_F2'])
        info['reference']='SIM_HOME_177mm'
    else:
        G = targets.load_golden(cid).Gc
        info['reference']='MEASURED_GC'
    t = targets.compute_targets(A,D,G,mount)
    info['targets']=t
    delta = np.r_[1000*t['delta_t_B_m'], Rotation.from_matrix(t['delta_R_B']).as_euler('xyz',degrees=True)]
    info['diagnostic_xyz_mm_rpy_deg']=delta
    print('Diagnostic', info['reference'], 'XYZ mm, RPY degrés',np.round(delta,3))
    rb.dump_doc(folder/'diagnostic.json',info)
    if reasons:
        return rejected(pair,', '.join(reasons),cid)
    if syn:
        # Les valeurs fictives de benchmark_m4 ne doivent pas remplacer la référence utilisée ici.
        result, command = rejected(pair,'Simulation hors ligne',cid)
        result.update(status='SYN',refined_by='M3T',initial={k:h[k] for k in ('B_T_F1','B_T_F2')},
                      refined=dict(B_T_F1=A,B_T_F2=D),residual_px=est['residual_px'],
                      observability=info['observability'],**{k:t[k] for k in ('B_T_P','B_T_P_star','delta_t_B_m','delta_R_B')})
        return result,command
    if rb.load_rig().status!='VALIDATED':
        return rejected(pair,'Étalonnage à valider',cid)
    hyp = dict(h,class_id=cid,B_T_F1=A,B_T_F2=D,initial_B_T_F1=h['B_T_F1'],initial_B_T_F2=h['B_T_F2'])
    limits=adm.load_limits()
    if s7 is not None:
        from tools.send_esp32 import settings, num
        car,maxmm=settings(ROOT)
        if not 0<=num(s7)<=maxmm or not car["real"]["course_verified"]:
            return rejected(pair,"Course S7 à valider",cid)
        limits.carriage_range_m=(-s7/1000,(maxmm-s7)/1000)
        collision=rb.load_doc(ROOT/'config/limits.yaml')['real']['collision_limits']
        boxes=np.asarray(collision["keepout_boxes_B"],dtype=float)
        if (boxes.ndim!=3 or boxes.shape[1:]!=(2,3) or not len(boxes)
            or not np.isfinite(boxes).all() or not np.all(boxes[:,0]<boxes[:,1])):
            return rejected(pair,"Géométrie P08 invalide",cid)
        limits.keepout_boxes_B=boxes.tolist()
        limits.rod_rod_min_m=num(collision["rod_rod_min_m"])
        if limits.rod_rod_min_m<=0:
            return rejected(pair,"Distance entre bielles invalide",cid)
    else:
        limits.carriage_range_m=None
    result, proposal = split.decide_step(hyp,est,pair_id=pair['pair_id'],cal_id=pair['calibration_id'],
        source='REAL',now_ns=time.monotonic_ns(),obs_ts_ns=min(v['timestamp_ns'] for v in pair['views'].values()),
        guard=adm.ClosedLoopGuard(),lim=limits,real_M2=mount,refined_by='M3T',
        physical_channel_order=rb.load_doc(ROOT/'config/limits.yaml')['real']['physical_channel_order'])
    rb.dump_doc(folder/'proposal_offline.json',proposal)
    if s7 is not None and proposal["action"] in ("P11","CARRIAGE_X") and proposal["admissible"] is True and result["status"]=="OK":
        from tools.send_esp32 import boot,permit,translate
        command=dict(proposal,schema_version="1.1",status="APPROVED",s7_current_mm=s7,
                     boot_id=boot(),physical_emission_allowed=True)
        translate(command,permit(ROOT,command),s7,True)
        return result,command
    return result,adm.hold_command(pair['pair_id'],pair['calibration_id'],'REAL',1,time.monotonic_ns(),
                                  'Relecture et diagnostic seulement. '+proposal['reason'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument('--example',choices=['demo','mismatch'])
    src.add_argument('--pair',type=Path,help='pair.json existant, chemins relatifs à la racine')
    src.add_argument('--live',action='store_true',help='Une paire des C920')
    parser.add_argument('--yolo',action='store_true',help='Remplacer les masques de démonstration par le modèle')
    parser.add_argument("--prepare-esp32",type=float,metavar="S7_ACTUEL_MM",help="Préparer une consigne réelle depuis une position S7 vérifiée")
    parser.add_argument("--confirm-port",help="Ouvrir la confirmation y/N du pont après une décision admissible")
    args = parser.parse_args()
    if args.prepare_esp32 is not None and not args.live:
        parser.error("--prepare-esp32 exige une nouvelle capture --live")
    if args.confirm_port and args.prepare_esp32 is None:
        parser.error("--confirm-port exige --prepare-esp32")
    run_id = time.strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:8]
    folder = ROOT/'runs'/run_id
    pair = None
    try:
        print('Dossier',folder,flush=True)
        if args.live:
            source = capture(run_id)
        else:
            source = ROOT/'data/demo'/args.example/'pair.json' if args.example else args.pair
            folder.mkdir(parents=True)
        doc = rb.load_doc(source)
        rb.validate_pair_doc(doc)
        if doc['source'] not in ('SYN','REAL') or not doc['stable'] or doc['pixel_domain']!='undistorted':
            raise ValueError('Paire instable ou domaine image incorrect')
        if doc['source']=='REAL':
            rig = rb.load_rig()
            if rig.source!='REAL' or rig.fingerprint!=doc.get('calibration_fingerprint'):
                raise ValueError('Calibration de la paire incohérente')
        for v in VIEWS:
            view=doc['views'][v]
            with Image.open(ROOT/view['image']) as im:
                if list(im.size)!=view['size_px']:
                    raise ValueError(f'Taille incorrecte {v}')
        pair=doc
        if not args.live:
            rb.dump_doc(folder/'pair.json',pair)
        if args.example and not args.yolo:
            print('Masques Blender fournis, YOLO ignoré')
            obs=rb.load_doc(source.with_name('observations.json'))
            rb.dump_doc(folder/'observations.json',obs)
        else:
            print('Détection YOLO',flush=True)
            obs=run_yolo.run_pair(ROOT,folder.relative_to(ROOT).as_posix(),run_yolo.load_detector(ROOT))
        check('observations',obs)
        if any(pair[k]!=obs[k] for k in ('pair_id','calibration_id')):
            raise ValueError('Observations sans correspondance')
        print('M3 · Recherche sur les silhouettes',flush=True)
        candidates=search.run_dir(ROOT,folder.relative_to(ROOT))
        check('candidates',candidates)
        print('M3',candidates['status'],candidates['reason'],flush=True)
        result, command = evaluate(folder,pair,obs,candidates,args.prepare_esp32)
        check('result',result)
        check('command_esp32' if command.get('schema_version')=='1.1' else 'command',command)
    except Exception as exc:
        reason = f'{type(exc).__name__}: {str(exc)[:450]}'
        print('HOLD',reason)
        if pair is not None:
            adm.write_run(folder,*rejected(pair,reason))
        return 2
    adm.write_run(folder,result,command)
    print(command['action'],command['reason'],flush=True)
    if args.confirm_port and command['physical_emission_allowed'] is True:
        import subprocess,sys
        return subprocess.call([sys.executable,str(ROOT/'tools/send_esp32.py'),'--port',args.confirm_port,'--command',str(folder/'command.json'),'--execute'])
    return 0


if __name__=='__main__':
    raise SystemExit(main())
