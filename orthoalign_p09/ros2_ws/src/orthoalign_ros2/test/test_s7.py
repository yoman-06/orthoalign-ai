import json,os,pty,threading,time
from pathlib import Path
import pytest
from orthoalign_ros2.usb import Link
from orthoalign_ros2 import common as c
import sys
sys.path.insert(0,str(Path(os.environ.get("ORTHOALIGN_ROOT",Path(__file__).resolve().parents[4]))))
from tools import send_esp32 as wire

def test_stop():
    master,slave=pty.openpty()
    link=Link(os.ttyname(slave))
    start=threading.Event()
    record=[]
    def device():
        for resp in (b'PONG',b'STATE 1 0 1500 10.074385',None,b'OK POSE\nOK STOP'):
            line=b''
            while not line.endswith(b'\n'):line+=os.read(master,1)
            record.append(line.strip())
            if resp:os.write(master,resp+b'\r\n')
            else:start.set()
    def move():
        try:link.move('POSE 1 0 0 0 0 0',lambda:None)
        except ValueError as e:record.append(str(e))
    try:
        threading.Thread(target=device,daemon=True).start()
        assert link.state()==(True,False,1500,10.074385)
        t=threading.Thread(target=move,daemon=True)
        t.start()
        assert start.wait(1)
        assert link.ask('STOP')=='OK STOP'
        t.join(1)
        assert 'ERR STOP' in record
        assert [x for x in record if isinstance(x,bytes)]==[b'PING',b'ETAT',b'POSE 1 0 0 0 0 0',b'STOP']
    finally:
        link.close()
        os.close(master)
        os.close(slave)

@pytest.mark.parametrize('case',['ok','sent','expired','boot','hold','digest','epoch','s7','rejected','invalid','motion'])
def test_gate(tmp_path,case):
    root=tmp_path
    folder=root/'runs'/'test'
    folder.mkdir(parents=True)
    for k in c.CONFIG:
        p=root/k
        p.parent.mkdir(exist_ok=True)
        c.put(p,{})
    c.put(root/'config/carriage.yaml',dict(CARRIAGE_MAX_MM=10.074385,X=dict(channel=6),Z=dict(enabled=False),
          real=dict(S7_channel_verified=True,course_verified=True,x_min_m=0,x_max_m=.010074385,
          S7_us_to_x_table_both_directions=dict(advance=[[1500,0]],**{'return':[[950,0.010074385]]}))))
    c.put(root/'config/limits.yaml',dict(motion_enabled=case!='motion',real=dict(physical_channel_order={f'S{i}':i for i in range(6)},
        commissioned_control_envelope=dict(p08_checked=True,firmware_axes_checked=True,path_checked=True))))
    c.put(root/'calibration/rig.yaml',dict(source='REAL',status='VALIDATED',calibration_id='rig001',fingerprint='abc'))
    ids=dict(source='REAL',pair_id='test',calibration_id='rig001')
    c.put(folder/'pair.json',dict(**ids,calibration_fingerprint='abc',stable=True))
    c.put(folder/'result.json',dict(**ids,status='OK',refined_by='M3T',class_id=1))
    d=dict(**ids,schema_version='1.1',sequence=1,status='APPROVED',frame='B',units=['m','rad'],
        action='CARRIAGE_X',target={'delta_X_B_m':.001},boot_id='old' if case=='boot' else wire.boot(),
        s7_current_mm=0,expires_ns=1 if case=='expired' else time.monotonic_ns()+2_000_000_000,
        reason={'invalid':'TYPE_INVALID','hold':'HOLD'}.get(case,'ok'),
        admissible=case!='rejected',physical_emission_allowed=True,advisory={})
    c.put(folder/'command.json',d)
    c.put(folder/'proposal_offline.json',dict(d,status='PROPOSAL',physical_emission_allowed=False))
    c.invalidate(root)
    c.put(root/'runs/.ros_latest',dict(id='test',epoch=c.generation(root),digest=c.digest(root,folder)))
    if case=='digest':c.put(root/'config/frames.yaml',{'changed':1})
    if case=='sent':(folder/'command.sent').touch()
    if case=='epoch':c.invalidate(root)
    if case=='ok':
        assert c.read_plan(root,'test',wire)[1][1]=='S7_MM 1'
    else:
        with pytest.raises(ValueError):
            c.check_s7(1200 if case=='s7' else 1500,10.074385,0,10.074385)
            c.read_plan(root,'test',wire)

@pytest.mark.parametrize('changed',[True,False])
def test_confirmation(monkeypatch,tmp_path,changed):
    from types import SimpleNamespace as NS
    from orthoalign_ros2 import esp32_bridge as mod
    from orthoalign_s7_interfaces.srv import Execute
    (tmp_path/'runs').mkdir()
    sent=[]
    def plan(root,run,wire,allow_expired=False):
        old=run=='first'
        assert not old or allow_expired
        line='S7_MM 2' if changed and not old else 'S7_MM 1'
        return dict(s7_current_mm=0),('CARRIAGE_X',line,'rig',0,1),-3000000000 if old else 1700000000
    def move(line,guard):
        guard()
        sent.append(line)
        return 'OK S7_MM 1'
    monkeypatch.setattr(mod,'read_plan',plan)
    monkeypatch.setattr(mod,'current',lambda root,run:tmp_path)
    obj=NS(dry=False,root=tmp_path,command=threading.Lock(),io=threading.Lock(),
           cancel=threading.Event(),mx=10.,renew=lambda run,x:'new',
           wire=NS(translate=lambda *a:None),
           link=NS(state=lambda:(True,False,1500,10.),move=move),publish=lambda *a:None,
           get_logger=lambda:NS(info=print,warn=print))
    req=Execute.Request(confirm=True,run_id='first')
    r=mod.Bridge.request(obj,req,Execute.Response(),False)
    assert r.run_id=='new'
    assert r.status==('RECONFIRM' if changed else 'OK')
    assert sent==([] if changed else ['S7_MM 1'])
