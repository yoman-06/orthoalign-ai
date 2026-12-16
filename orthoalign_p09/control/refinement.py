"""Passage des candidats M3 aux quatre modalités RGB du kit DLR."""
from pathlib import Path
import hashlib
import json
import subprocess

import numpy as np
import yaml

from calibration.rig_to_base import REPO_ROOT as ROOT
from coarse import score, search
from control import targets
from geometry import project


def run_native(folder, pair, cid, hyp, mount):
    binary = ROOT / 'build/refine'
    if not binary.is_file():
        raise FileNotFoundError("Compiler build/refine avec CMake ou make native.")
    meshes = yaml.safe_load((ROOT / 'assets/mesh_frames.yaml').read_text())
    config = dict(views=[], fragments=[], steps=8)
    digest = hashlib.sha256(binary.read_bytes())
    for name in ('Top', 'Side'):
        view = pair['views'][name]
        K = np.asarray(view['K'])
        config['views'].append(dict(name=name, image=str(ROOT / view['image']),
            k=[K[0,0], K[1,1], K[0,2], K[1,2]], camera=np.ravel(view['B_T_C']).tolist()))
    for i, names in enumerate([('Banc.040','Banc.041'), ('Pince_mobile_A','Pince_mobile_B')],1):
        mesh = ROOT / meshes['bone_meshes'][str(cid)][f'T0{i}']
        digest.update(mesh.read_bytes())
        offset = project.rx(-np.radians(hyp['mount_deg'][0])) if i == 1 else project.inv_T(mount)
        config['fragments'].append(dict(mesh=str(mesh), start=np.ravel(hyp[f'B_T_F{i}']).tolist(),
            jaws=[str(ROOT / meshes['occluder_meshes'][n]) for n in names], offset=offset.ravel().tolist()))
    cache = ROOT / 'build/cache' / digest.hexdigest()[:16]
    cache.mkdir(parents=True, exist_ok=True)
    config['cache'] = str(cache)
    inputs, outputs = folder/'refine_input.json', folder/'refine_output.json'
    inputs.write_text(json.dumps(config, allow_nan=False))
    with (folder/'refine.log').open('w') as log:
        subprocess.run([binary,inputs,outputs],cwd=ROOT,check=True,stdout=log,
                       stderr=subprocess.STDOUT,timeout=600)
    raw = json.loads(outputs.read_text())
    def pose(key):
        return project.as_T(np.array(raw[key]).reshape(4,4),atol=1e-5)
    H = np.array(raw['H_rotation_translation']).reshape(6,6)
    # M3T ordonne les rotations avant les translations. Le contrôle Python fait l'inverse.
    return pose('T01'),pose('T02'),pose('previous_T02'),np.roll(H,(3,3),axis=(0,1))


def assess(pair, obs, candidates, refined):
    A,D,previous,H = refined
    hyp = candidates['hypotheses'][0]
    instances, errors = search.load_masks(ROOT, obs, pair)
    if errors:
        raise ValueError(errors)
    masks = {}
    for v, items in instances.items():
        by_id = {x['instance_id']:x['mask'] for x in items}
        masks[v] = {role:by_id[i] for role,i in candidates['roles'][v].items()}
    store = score.MeshStore(ROOT)
    scorer = score.Scorer(pair['views'], masks, store.bones(candidates['class_id']),store.occluders())
    angles = np.radians(hyp['mount_deg'])
    quality, parts, _ = scorer.score(A,D,*angles,detail=True)
    visibility = scorer.visibility(A,D,*angles)
    mm,deg = targets.pose_error(previous,D)
    est = dict(H=H, score_gap=hyp['ambiguity']['margin_to_best_distinct'],
               stability=dict(mm=mm,deg=deg), residual_px={}, iou_by_view={}, visibility={})
    for v in ('Top','Side'):
        for role in ('F1','F2'):
            part = parts[f'{v}/{role}']
            key = f'{role}_{v}'
            est['residual_px'][key] = part['chamfer_px']
            est['iou_by_view'][key] = part['iou']
            est['visibility'][key] = visibility[v][role]
    return quality, est
