import copy,json,os,math,time,threading,pty,sys
from pathlib import Path
import pytest
from tools import send_esp32 as b

def command():
    return dict(schema_version="1.1",pair_id="test",calibration_id="rig001",source="REAL",sequence=1,
        status="APPROVED",frame="B",units=["m","rad"],action="CARRIAGE_X",target={"delta_X_B_m":.001},
        boot_id=b.boot(),s7_current_mm=0,expires_ns=time.monotonic_ns()+2_000_000_000,reason="ok",
        admissible=True,physical_emission_allowed=True,advisory={})

@pytest.mark.parametrize("key,val",[("action","HOLD"),("status","HOLD"),("physical_emission_allowed",False),
    ("admissible",False),("status","REJECTED"),("reason","TYPE_INVALID:CLASS_DISPARITY"),("source","SYN"),
    ("expires_ns",1),("advisory",{"feasible":False}),("target",{"delta_X_B_m":float("inf")}),("boot_id","old")])
def test_refusal(key,val):
    doc=command();doc[key]=val
    with pytest.raises(ValueError): b.translate(doc,10,0,True)

def test_translations():
    d=command()
    assert b.translate(d,10,2,True)=="S7_MM 3"
    with pytest.raises(ValueError):b.translate(d,10,10)
    with pytest.raises(ValueError):b.translate(d,10)
    d.update(action="P11",target={"firmware_pose":dict(zip(b.AXES,[.001,-.002,0,math.radians(3),0,0]))})
    assert b.translate(d,10,0,True)=="POSE 1 -2 0 3 0 0"
    d["action"]="ALIGN";d["target"]["s7_mm"]=3
    assert b.translate(d,10,0,True)=="ALIGN 3 1 -2 0 3 0 0"

def test_usb(tmp_path,monkeypatch):
    pytest.importorskip("serial")
    def write(name,d):
        f=tmp_path/name;f.parent.mkdir(exist_ok=True,parents=True);f.write_text(json.dumps(d))
    monkeypatch.setattr(b,"ROOT",tmp_path)
    write("config/carriage.yaml",dict(CARRIAGE_MAX_MM=10.074385,X=dict(channel=6),Z=dict(enabled=False),
          real=dict(S7_channel_verified=True,course_verified=True,x_min_m=0,x_max_m=.010074385,
          S7_us_to_x_table_both_directions=dict(advance=[[1500,0]],**{"return":[[1500,0]]}))))
    write("config/limits.yaml",dict(motion_enabled=True,real=dict(physical_channel_order={f"S{i}":i for i in range(6)},
        commissioned_control_envelope=dict(p08_checked=True,firmware_axes_checked=True,path_checked=True))))
    write("calibration/rig.yaml",dict(source="REAL",status="VALIDATED",calibration_id="rig001"))
    write("result.json",dict(status="OK",source="REAL",refined_by="M3T",pair_id="test",calibration_id="rig001"))
    d=command()
    write("command.json",d)
    write("proposal_offline.json",dict(d,status="PROPOSAL",physical_emission_allowed=False))
    master,slave=pty.openpty();seen=[]
    def answer():
        for response in ["PONG","STATE 1 0 1500 10.074385","OK S7_MM 1.000000"]:
            msg=b""
            while not msg.endswith(b"\n"):msg+=os.read(master,1)
            seen.append(msg)
            os.write(master,(response+"\r\n").encode())
    th=threading.Thread(target=answer,daemon=True)
    th.start()
    try:
        monkeypatch.setattr(sys,"argv",["send","--execute","--command",str(tmp_path/"command.json"),"--port",os.ttyname(slave)])
        monkeypatch.setattr("builtins.input",lambda _:"n")
        b.main()
        assert not seen
        monkeypatch.setattr("builtins.input",lambda _:"y")
        b.main()
        th.join(1)
        assert seen==[b"PING\n",b"ETAT\n",b"S7_MM 1\n"]
        assert (tmp_path/"command.sent").is_file()
    finally:
        os.close(slave);os.close(master)

def test_timeout(monkeypatch):
    seen=[]
    def fake(link,line,t):
        seen.append(line)
        if line=="PING":return "PONG"
        if line=="ETAT":return "STATE 1 0 1500 10.074385"
        if line=="STOP":return "OK STOP"
        raise TimeoutError()
    monkeypatch.setattr(b,"exchange",fake)
    with pytest.raises(TimeoutError):b.transact(None,"POSE 0 0 0 0 0 0",.1,lambda *a:None)
    assert seen[-1]=="STOP"
