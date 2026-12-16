import json,time
import numpy as np
import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from orthoalign_s7_interfaces.msg import Esp32State
from .common import init,param,BASE,PREFIX,read,matrix,fill_pose,require

def transform(parent,child,m,stamp):
    t=TransformStamped()
    t.header.frame_id=parent
    t.header.stamp=stamp
    t.child_frame_id=child
    fill_pose(t.transform.translation,t.transform.rotation,m)
    return t

def tree(s,configs,x):
    from scipy.spatial.transform import Rotation
    frames,mounts,golden,car=configs
    require(not car['Z']['enabled'] and car['X']['channel']==6,'Configuration chariot')
    a=matrix(s['A'])
    d=matrix(s['D'])
    r1,r2=s['mounts']
    if s['real']:
        require(s['valid'],'Pose refusée')
        name=('transversale','oblique_30','chevron')[s['class_id']]
        m=matrix(mounts['real']['M2_per_reproducible_mount_and_class'][name][str(r2)])
        g=matrix(golden['real_Gc'][name]['F1_T_F2_at_approved_reduction'])
        require(frames['real']['P_home_measured'] is not None,'Home P11 absent')
    else:
        m=matrix(mounts['M2_P_T_F2_roll0'])
        m[:3,:3]=m[:3,:3]@Rotation.from_euler('x',r2,degrees=True).as_matrix()
        g=matrix(golden['legacy_reference_F1_T_F2'])
    p=d@np.linalg.inv(m)
    require(np.allclose(p,matrix(s['P']),atol=1e-5),'Montage P11 incompatible')
    # Origine du chariot au centre du repère F1 au moment de la mesure, axes de B.
    car0=np.eye(4)
    car0[:3,3]=a[:3,3]
    carx=car0.copy()
    carx[0,3]+=(x-s['x'])*.001
    rel=np.linalg.inv(car0)@a
    return [(BASE,'carriage_x',carx),('carriage_x','T01_bone',rel),
            (BASE,'P11_platform',p),('P11_platform','T02_bone',m),
            (BASE,'golden_target_Gc',carx@rel@g)]

class Frames(Node):
    def __init__(self):
        super().__init__('orthoalign_tf_node')
        root,self.dry=init(self)
        from tools.send_esp32 import load
        self.configs=[load(root/'config'/f'{name}.yaml') for name in ('frames','mounts','golden','carriage')]
        self.stat=StaticTransformBroadcaster(self)
        self.dyn=TransformBroadcaster(self)
        self.snap=None
        self.state=None
        self.moved=False
        self.last=0.
        self.ttl=param(self,'pose_ttl_s',15.0)
        meta=load(root/'calibration/rig.yaml')
        mode=param(self,'input_mode','auto')
        self.real=not self.dry or mode=='live'
        if self.real:
            from calibration.rig_to_base import load_rig
            rig=load_rig(root/'calibration/rig.yaml')
            require(rig.source=='REAL' and (self.dry or rig.status=='VALIDATED'),'Calibration réelle requise')
            self.cid=rig.calibration_id
            cams=rig.B_T_C
        else:
            demo=read(root/'data/demo/demo/pair.json')
            self.cid=demo['calibration_id']
            cams={k:v['B_T_C'] for k,v in demo['views'].items()}
        stamp=self.get_clock().now().to_msg()
        self.stat.sendTransform([transform(BASE,'cam_'+k.lower(),v,stamp) for k,v in cams.items()])
        self.create_subscription(String,PREFIX+'snapshot',self.accept,1)
        self.create_subscription(Esp32State,PREFIX+'esp32_state',self.update,1)
        self.create_timer(.1,self.refresh)
    def update(self,msg):
        self.state=(time.monotonic(),msg)
        if msg.busy:self.moved=True
        if not self.dry and (not msg.connected or not msg.armed):self.snap=None
    def accept(self,msg):
        self.snap=None
        try:
            snap=json.loads(msg.data)
            if not snap or self.real!=snap['real'] or self.cid!=snap['calibration']:return
            if self.real and not snap['valid']:return
            if 'A' not in snap:return
            if not self.real:self.get_logger().warn('Simulation : TF de diagnostic, sans autorisation de mouvement')
            self.moved=False
            self.snap=snap
            self.last=time.monotonic()
        except Exception as e:self.get_logger().error(str(e))
    def refresh(self):
        s=self.snap
        if not s:return
        if self.real and time.monotonic()-self.last>self.ttl:return
        x=s['x']
        if not self.dry:
            if not self.state or time.monotonic()-self.state[0]>1.5:return
            st=self.state[1]
            if not st.connected or st.simulated or st.busy or not st.armed:return
            x=st.s7_mm
        try:
            stamp=self.get_clock().now().to_msg()
            links=tree(s,self.configs,x)
            if self.moved or abs(x-s["x"])>0.03:
                links=[links[0],links[1],links[4]]
            self.dyn.sendTransform([transform(a,b,m,stamp) for a,b,m in links])
        except Exception as e:
            self.snap=None
            self.get_logger().error(str(e))

def main():
    rclpy.init()
    n=Frames()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
