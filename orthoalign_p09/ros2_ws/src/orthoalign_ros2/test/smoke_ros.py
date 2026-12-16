"""Sonde réservée au lancement dry_run:=true use_yolo:=false input_mode:=auto."""
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from orthoalign_s7_interfaces.msg import Esp32State
from orthoalign_s7_interfaces.srv import CaptureAndPlan, Execute
from std_srvs.srv import Trigger
rclpy.init()
n=rclpy.create_node('orthoalign_probe')
seen={}
frames=set()
def wait(cond):
    end=time.monotonic()+17
    while not cond():
        assert time.monotonic()<end,(list(seen),frames)
        rclpy.spin_once(n,timeout_sec=.1)
def call(name,kind,**kw):
    c=n.create_client(kind,'/orthoalign/'+name)
    assert c.wait_for_service(timeout_sec=8),name
    f=c.call_async(kind.Request(**kw))
    wait(f.done)
    return f.result()
for kind,keys in [(Image,['top/image_raw','side/image_raw','debug/overlay']),
                  (String,['m4/command_json']),(Esp32State,['esp32_state']),
                  (PoseStamped,['t01/pose','t02/pose'])]:
    for k in keys:
        n.create_subscription(kind,'/orthoalign/'+k,lambda m,key=k:seen.update({key:m}),2)
for t in ['/tf','/tf_static']:
    n.create_subscription(TFMessage,t,lambda m:frames.update(x.child_frame_id for x in m.transforms),
        10 if t=='/tf' else QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
wait(lambda:'esp32_state' in seen)
if not seen['esp32_state'].simulated:raise RuntimeError('Simulation uniquement')
r=call('capture_and_plan',CaptureAndPlan,s7_current_mm=0.,s7_verified=True)
print(r.status,r.reason,r.run_id,flush=True)
assert r.success and not r.admissible and r.status=='HOLD'
wait(lambda:len(seen)==7 and {'cam_top','cam_side','carriage_x','P11_platform','T01_bone','T02_bone','golden_target_Gc'}<=frames)
for k,v in seen.items():
    if isinstance(v,Image):assert len(v.data)==v.width*v.height*3>0
    if isinstance(v,PoseStamped):assert v.header.frame_id=='base_p09'
for op in ['execute','home']:
    assert not call('esp32/'+op,Execute,confirm=True,run_id=r.run_id).success
assert call('esp32/stop',Trigger).success
print('OK',sorted(seen),sorted(frames))
n.destroy_node()
rclpy.shutdown()
