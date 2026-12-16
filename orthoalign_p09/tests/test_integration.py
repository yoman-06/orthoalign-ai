"""Contrôles des frontières M1–M4 sans matériel."""
import json
import subprocess
import sys
import numpy as np
import pytest
from start import ROOT, check, rejected
from calibration import rig_to_base as rb
from control import refinement, admissibility as adm
from geometry import project


def test_pilot_contracts():
    for name in ('demo','mismatch'):
        folder = ROOT/'data/demo'/name
        pair = rb.load_doc(folder/'pair.json')
        rb.validate_pair_doc(pair)
        obs = rb.load_doc(folder/'observations.json')
        check('observations',obs)
        assert pair['pair_id']==obs['pair_id']
        r,c = rejected(pair,'diagnostic')
        check('result',r)
        check('command',c)
        assert not c['physical_emission_allowed'] and c['target'] is None


def test_rotation_order():
    mat = rb.make_T(rb.rpy_to_R(.15,-.22,.31),[0.,0.,0.])
    cmd = adm.pose_to_firmware(mat,np.eye(4))
    assert np.allclose([cmd['roll_rad'],cmd['pitch_rad'],cmd['yaw_rad']],[-.15,.22,.31])


@pytest.mark.skipif(not (ROOT/'build/refine').exists(),reason='M3T à compiler')
def test_native_rgb_with_known_start(tmp_path):
    folder=ROOT/'data/demo/demo'
    pair=rb.load_doc(folder/'pair.json')
    # Ce test isolé de M4 utilise le GT comme amorce. Le Start utilise la sortie de M3.
    h=rb.load_doc(folder/'truth.json')
    h['mount_deg']=[0,0]
    A,D,prev,H=refinement.run_native(tmp_path,pair,1,h,project.tx(.002))
    assert np.isfinite(H).all() and H.shape==(6,6) and np.linalg.norm(H)>0
    assert np.allclose(A[:3,:3],np.eye(3),atol=1e-6)
    assert abs(A[1,3])<1e-6
    assert not np.array_equal(prev,D)


@pytest.mark.skipif(not (ROOT/'build/ik_preview').exists(),reason='Prévisualisation IK à compiler')
def test_ik_home():
    text=subprocess.check_output([ROOT/'build/ik_preview',*['0']*6],text=True)
    angles=[float(row.split()[1]) for row in text.splitlines()[1:]]
    assert len(angles)==6 and max(map(abs,angles))<1e-8
