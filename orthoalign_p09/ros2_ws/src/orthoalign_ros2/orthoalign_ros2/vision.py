import json,time
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from orthoalign_s7_interfaces.msg import Esp32State
from orthoalign_s7_interfaces.srv import CaptureAndPlan
from .common import (PREFIX,BASE,init,param,require,put,mutex,generation,current,digest,fill_pose,check_s7)
from . import pipeline

def image(arr,frame,stamp):
    m=Image()
    m.header.frame_id=frame
    m.header.stamp=stamp
    m.height,m.width=arr.shape[:2]
    m.encoding='bgr8'
    m.step=m.width*3
    m.data=arr.tobytes()
    return m

class Vision(Node):
    def __init__(self):
        super().__init__('orthoalign_vision_node')
        self.root,self.dry=init(self)
        from tools.send_esp32 import settings
        self.maximum=settings(self.root)[1]
        self.yolo=param(self,'use_yolo',True)
        self.mode=param(self,'input_mode','auto')
        if self.mode=='auto':
            self.mode=('demo' if self.yolo else 'replay') if self.dry else 'live'
        self.state=None
        self.create_subscription(Esp32State,PREFIX+'esp32_state',self.update,5)
        self.pubs={k:self.create_publisher(kind,PREFIX+k,1) for kind,keys in [
            (Image,['top/image_raw','side/image_raw','debug/overlay']),
            (PoseStamped,['t01/pose','t02/pose']),(String,['m4/command_json','snapshot'])] for k in keys}
        self.create_service(CaptureAndPlan,PREFIX+'capture_and_plan',self.capture,
                            callback_group=MutuallyExclusiveCallbackGroup())
    def update(self,msg):
        self.state=(time.monotonic(),msg)
    def verify(self,x):
        require(0<=x<=self.maximum,'S7 hors course')
        if self.dry:return
        require(self.state is not None,'ETAT indisponible')
        t,s=self.state
        require(time.monotonic()-t<1.5 and s.connected and not s.simulated and not s.busy and s.armed,'ETAT périmé, occupé ou désarmé')
        check_s7(s.s7_us,s.carriage_max_mm,x,self.maximum)
    def capture(self,q,a):
        a.status='HOLD'
        a.action='HOLD'
        try:
            with mutex(self.root):
                if q.refresh_of: current(self.root,q.refresh_of)
                latest=self.root/'runs/.ros_latest'
                epoch=generation(self.root)
                put(latest,dict(id='',epoch=epoch))
                self.pubs['snapshot'].publish(String(data='{}'))
                require(q.s7_verified,'Confirmer la position de départ S7')
                self.verify(q.s7_current_mm)
                folder=pipeline.run(self.root,self.mode,self.yolo,self.dry,q.s7_current_mm)
                a.run_id=folder.name
                a.run_path=str(folder)
                snap,cmd,pair=pipeline.snapshot(self.root,folder,q.s7_current_mm,self.dry)
                self.verify(q.s7_current_mm)
                require(epoch==generation(self.root),'Arrêt ou reconnexion pendant la mesure')
                a.command_json=(folder/'command.json').read_text()
                a.status=cmd['status']
                a.action=cmd['action']
                a.reason=cmd['reason']
                a.poses_valid=snap['valid']
                a.admissible=bool(cmd['admissible'] and a.poses_valid)
                stamp=self.get_clock().now().to_msg()
                poses=[]
                if a.poses_valid or ('A' in snap and not snap['real']):
                    for k in ('A','D'):
                        p=PoseStamped()
                        p.header.stamp=stamp
                        p.header.frame_id=BASE
                        fill_pose(p.pose.position,p.pose.orientation,snap[k])
                        poses.append(p)
                    a.t01,a.t02=poses
                if not self.dry and a.admissible and cmd['physical_emission_allowed'] is True:
                    put(latest,dict(id=folder.name,epoch=epoch,digest=digest(self.root,folder)))
                self.pubs['m4/command_json'].publish(String(data=a.command_json))
                self.pubs['snapshot'].publish(String(data=json.dumps(snap,allow_nan=False)))
                for k,p in zip(['t01/pose','t02/pose'],poses):
                    self.pubs[k].publish(p)
                a.success=True
                # Avoid delaying delivery of the service result by full-resolution reprojection.
                self.executor.create_task(self.visualise,folder,snap,pair,stamp)
        except Exception as e:
            a.success=False
            a.admissible=False
            a.status=a.action='HOLD'
            a.reason=str(e)
            a.command_json=json.dumps(dict(action='HOLD',status='HOLD',reason=str(e),admissible=False,physical_emission_allowed=False))
            self.pubs['m4/command_json'].publish(String(data=a.command_json))
            self.get_logger().error(str(e))
        return a
    def visualise(self,folder,snap,pair,stamp):
        try:
            raw,overlay=pipeline.images(self.root,folder,snap,pair)
            for role,pix in raw.items():
                self.pubs[role.lower()+'/image_raw'].publish(image(pix,'cam_'+role.lower(),stamp))
            self.pubs['debug/overlay'].publish(image(overlay,'',stamp))
        except Exception as e:
            self.get_logger().error('Diagnostic images : '+str(e))

def main():
    rclpy.init()
    n=Vision()
    executor=MultiThreadedExecutor(num_threads=4)
    executor.add_node(n)
    try:executor.spin()
    except KeyboardInterrupt:pass
    finally:
        executor.shutdown()
        n.destroy_node()
        rclpy.try_shutdown()
