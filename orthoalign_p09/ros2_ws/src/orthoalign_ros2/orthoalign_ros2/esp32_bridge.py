"""No ROS topic writes to USB. All movements are service calls with confirmation."""
import os
import sys
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from std_srvs.srv import Trigger
from orthoalign_s7_interfaces.msg import Esp32State
from orthoalign_s7_interfaces.srv import Execute,CaptureAndPlan
from .common import (init,param,PREFIX,BASE,require,mutex,generation,invalidate,
                     read_plan,check_s7,current)
from .usb import Link

class Bridge(Node):
    def __init__(self):
        super().__init__('orthoalign_esp32_bridge_node')
        self.root,self.dry=init(self)
        from tools import send_esp32
        self.wire=send_esp32
        _,self.mx=self.wire.settings(self.root)
        self.port=param(self,'port','/dev/ttyUSB0')
        self.io=threading.Lock()
        self.command=threading.Lock()
        self.cancel=threading.Event()
        self.link=None
        self.state=self.create_publisher(Esp32State,PREFIX+'esp32_state',5)
        self.create_service(Trigger,PREFIX+'esp32/stop',self.stop,callback_group=MutuallyExclusiveCallbackGroup())
        self.create_service(Execute,PREFIX+'esp32/execute',self.execute,callback_group=MutuallyExclusiveCallbackGroup())
        self.create_service(Execute,PREFIX+'esp32/home',self.home,callback_group=MutuallyExclusiveCallbackGroup())
        self.client=self.create_client(CaptureAndPlan,PREFIX+'capture_and_plan',callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(.4,self.poll,callback_group=MutuallyExclusiveCallbackGroup())
        if not self.dry:
            self.link=Link(self.port)
            invalidate(self.root)
        self.get_logger().info('Simulation sans USB' if self.dry else 'Port exclusif '+self.port+' à 115200')
    def publish(self,detail,state=None):
        m=Esp32State()
        m.header.stamp=self.get_clock().now().to_msg()
        m.header.frame_id=BASE
        m.simulated=self.dry
        m.connected=state is not None and not self.dry
        m.s7_us=-1
        m.s7_mm=float('nan')
        m.detail=detail
        if state:
            m.armed,m.busy,m.s7_us,m.carriage_max_mm=state
            m.s7_mm=(1500-m.s7_us)*m.carriage_max_mm/550
        self.state.publish(m)
    def poll(self):
        if self.dry:
            self.publish('SIMULATION',(False,False,1500,self.mx))
            return
        if not self.io.acquire(False):return
        try:
            state=self.link.state()
            if not state[0] or state[1]:
                if not self.cancel.is_set():
                    self.cancel.set()
                    invalidate(self.root)
            self.publish('ETAT',state)
        except Exception as e:
            self.cancel.set()
            invalidate(self.root)
            self.publish(str(e))
        finally:self.io.release()
    def stop(self,q,a):
        if self.dry:
            a.success=True
            a.message='DRY_RUN STOP sans USB'
            return a
        self.cancel.set()
        try:
            # Bypass service, camera, file and polling locks.
            a.message=self.link.ask('STOP',1.)
            a.success=a.message=='OK STOP'
        except Exception as e:
            a.success=False
            a.message='STOP non confirmé, vérifier AU : '+str(e)
        finally:
            invalidate(self.root)
            self.publish(a.message)
        return a
    def renew(self,run,x):
        require(self.client.service_is_ready(),'Service vision indisponible')
        req=CaptureAndPlan.Request()
        req.s7_current_mm=x
        req.s7_verified=True
        req.refresh_of=run
        future=self.client.call_async(req)
        end=time.monotonic()+900
        while not future.done():
            if self.cancel.wait(.03) or time.monotonic()>end:
                future.cancel()
                invalidate(self.root)
                raise ValueError('Renouvellement interrompu')
        r=future.result()
        require(r.success and r.admissible and r.status=='APPROVED','Nouvelle mesure refusée : '+r.reason)
        return r.run_id
    def execute(self,q,a):
        return self.request(q,a,False)
    def home(self,q,a):
        return self.request(q,a,True)
    def request(self,q,a,home):
        a.status='HOLD'
        a.run_id=q.run_id
        if not q.confirm:
            a.message='Confirmation explicite requise'
            return a
        if self.dry:
            a.message='DRY_RUN : aucune émission'
            return a
        if not self.command.acquire(False):
            a.message='Commande en cours'
            return a
        try:
            self.cancel.clear()
            epoch=generation(self.root)
            doc,sig,left=read_plan(self.root,q.run_id,self.wire,True)
            require(left>=-60_000_000_000,'Ancienne décision : refaire une capture')
            if left<600_000_000:
                a.run_id=self.renew(q.run_id,doc['s7_current_mm'])
                _,new_sig,_=read_plan(self.root,a.run_id,self.wire)
                if sig!=new_sig:
                    a.status='RECONFIRM'
                    a.message='Consigne modifiée. Relire la nouvelle mesure et confirmer son run_id.'
                    return a
            with mutex(self.root),self.io:
                doc,now,_=read_plan(self.root,a.run_id,self.wire)
                require(now==sig,'Décision modifiée')
                state=self.link.state()
                armed,busy,us,mx=state
                require(armed and not busy,'ESP32 désarmé ou occupé')
                check_s7(us,mx,doc['s7_current_mm'],self.mx)
                line='HOME' if home else sig[1]
                if home:
                    cfg=self.wire.load(self.root/'config/limits.yaml')['real']['commissioned_control_envelope']
                    require(cfg.get('home_path_checked') is True,'Retour home non qualifié')
                d,key,_=read_plan(self.root,a.run_id,self.wire)
                require(d==doc and key==sig,'Plan changé')
                folder=current(self.root,a.run_id)
                def guard():
                    require(not self.cancel.is_set() and generation(self.root)==epoch,'STOP prioritaire')
                    with (folder/'command.sent').open('x') as out:
                        out.write(line+'\n')
                    self.wire.translate(d,mx,d['s7_current_mm'],True)
                    require(not self.cancel.is_set(),'STOP prioritaire')
                self.publish('Envoi '+line,(True,True,us,mx))
                self.get_logger().info('TX '+line)
                a.message=self.link.move(line,guard)
                a.status='OK'
                a.success=True
                invalidate(self.root)
        except Exception as e:
            a.message=str(e)
            self.get_logger().warn(a.message)
        finally:self.command.release()
        return a

def main():
    if os.environ.get("ORTHO_LEGACY_HARDWARE") != "1":
        print("Ancien pont ROS P09 désactivé : le contrôleur orthoalign_live est seul "
              "propriétaire du port ESP32. Pour un essai legacy explicite : "
              "ORTHO_LEGACY_HARDWARE=1 ros2 run orthoalign_ros2 orthoalign_esp32_bridge_node",
              file=sys.stderr)
        return
    rclpy.init()
    n=Bridge()
    ex=MultiThreadedExecutor(num_threads=6)
    ex.add_node(n)
    try:ex.spin()
    except KeyboardInterrupt:pass
    finally:
        if n.link:
            if n.command.locked():
                n.cancel.set()
                try:n.link.ask('STOP',1.)
                except Exception:pass
            n.link.close()
        ex.shutdown()
        n.destroy_node()
        rclpy.try_shutdown()
