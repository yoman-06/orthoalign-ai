from calibration import capture_lock as c
import numpy as np
import pytest
from pathlib import Path
import threading

def test_mode():
    cfg=c.load_config(Path(__file__).resolve().parents[1]/'calibration/capture.nextronic.json')
    assert cfg.width==1280 and cfg.height==720 and len(cfg.controls)==5
    mode=dict(width=1280,height=720,fourcc='MJPG',fps=15.)
    assert not c.check_mode(mode,cfg)
    for fps in [0,30,120,float('nan')]:
        assert c.check_mode(dict(mode,fps=fps),cfg)
    with pytest.raises(c.ConfigIncomplete):cfg.require("max_dt_ns")

def test_bands(tmp_path):
    barrier=threading.Barrier(2,timeout=3)
    class Cam:
        def __init__(self,d):
            self.i=0
            self.d=d
        def grab(self):
            barrier.wait()
            self.i+=1
            img=np.full((180,320,3),128,np.uint8)
            if self.d:img[self.i%2::2]=80
            return c.Frame(img,self.i*66666667+self.d)
    r=c.measure_sync(Cam(0),Cam(3000000),12,purge=2,out=tmp_path)
    assert r['dt_ms']['median']==3
    assert r['Top']['fps_host']==pytest.approx(15)
    assert r['Top']['band_rms']==0 and r['Side']['band_rms']>15
    assert len(list(tmp_path.glob('*.png')))==8

def test_hardware_mock(tmp_path,monkeypatch):
    import json
    doc=json.loads((Path(__file__).resolve().parents[1]/'calibration/capture.nextronic.json').read_text())
    doc.update(top_device='top',side_device='side',purge_frames=2)
    monkeypatch.chdir(tmp_path)
    Path('cfg').write_text(json.dumps(doc))
    class Cam:
        def __init__(self,*args):self.cap=self
        def release(self):pass
        def grab(self):return c.Frame(np.full((720,1280,3),125,np.uint8),123)
        def negotiated_mode(self):return dict(width=1280,height=720,fourcc='MJPG',fps=15)
    monkeypatch.setattr(c,'OpenCVV4L2Source',Cam)
    monkeypatch.setattr(c,'resolve_stable_device',lambda d,s:dict(device=d))
    monkeypatch.setattr(c,'lock_controls',lambda d,x:dict(locked_ok=True,readback=x))
    monkeypatch.setattr(c,'read_controls',lambda d:{k:dict(value=v) for k,v in doc['controls'].items()})
    assert c.main(['lock','--config','cfg','--out','locks.json'])==0
    assert json.loads(Path('locks.json').read_text())['Top']['exposure_and_focus_unverified']
    args=['shot','--config','cfg','--role','jig','--out','jig']
    assert c.main(args)==0
    assert len(list(Path('jig').glob('*.png')))==2
    assert c.main(args)==2
