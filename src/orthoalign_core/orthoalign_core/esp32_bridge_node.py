"""esp32_bridge_node: ROS 2 <-> ESP32 'hexapod' (6 servos + crank-slider servo).

The ESP32 computes the servo angles (hexapod IK + crank-slider) from the pose.
Jetson -> ESP32 (text lines, mm and degrees):
  EN 1|0                          enable / disable servo outputs
  MOVE s w h r p y                absolute pose
  SRV <i> <deg>                   raw servo test (i = 0..5 hexapod, 6 = crank)  [assembly / calibration]
  STOP | HOME | SPD <deg_per_s>
ESP32 -> Jetson:
  READY | ACK <cmd> | ERR <code> | POS s w h r p y   (~10 Hz)
"""
import math
import os
import rclpy
import sys
import threading
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Trigger
from orthoalign_interfaces.msg import Pose6D
from .qos import RELIABLE_QOS
from .serial_link import SerialLink

MM, DEG = 1000.0, 180.0 / math.pi


class Esp32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_bridge_node')
        self.declare_parameter('port', '/dev/esp32_hexapod')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('mock', False)
        self.declare_parameter('auto_enable', False)   # send EN 1 on connect (keep false while assembling)
        self.declare_parameter('link_timeout_s', 1.5)
        self.declare_parameter('ack_timeout_s', 1.0)

        self.mock = self.get_parameter('mock').value
        self.mock_pose = [0.0] * 6
        self.ack = {k: threading.Event() for k in ('STOP', 'HOME', 'EN')}
        self.last_pos = None
        self.link = SerialLink(self.get_parameter('port').value, self.get_parameter('baud').value,
                               self.on_line, self.get_logger(), self.mock, self.on_connect)

        self.pub = self.create_publisher(Pose6D, '/ortho/pose_state', RELIABLE_QOS)
        self.create_subscription(Pose6D, '/ortho/pose_command', self.on_cmd, RELIABLE_QOS)
        self.create_subscription(Float32MultiArray, '/hexapod/servo_raw', self.on_raw, RELIABLE_QOS)
        self.create_service(Trigger, '/esp32/stop', lambda q, r: self.simple('STOP', 'STOP', r))
        self.create_service(Trigger, '/esp32/home', lambda q, r: self.simple('HOME', 'HOME', r))
        self.create_service(Trigger, '/hexapod/enable', lambda q, r: self.simple('EN 1', 'EN', r))
        self.create_service(Trigger, '/hexapod/disable', lambda q, r: self.simple('EN 0', 'EN', r))
        self.create_timer(0.1, self.tick)

    def on_connect(self):
        if self.get_parameter('auto_enable').value:
            self.link.write('EN 1')

    # ---- ROS -> ESP32
    def on_cmd(self, m: Pose6D):
        if self.mock:
            self.mock_pose = [m.surge, m.sway, m.heave, m.roll, m.pitch, m.yaw]
        v = [m.surge * MM, m.sway * MM, m.heave * MM, m.roll * DEG, m.pitch * DEG, m.yaw * DEG]
        self.link.write('MOVE ' + ' '.join(f'{x:.3f}' for x in v))

    def on_raw(self, m: Float32MultiArray):
        """ros2 topic pub --once /hexapod/servo_raw std_msgs/Float32MultiArray "{data: [0, 90]}" """
        if len(m.data) != 2 or not 0 <= int(m.data[0]) <= 6:
            self.get_logger().warn('servo_raw expects [index 0..6, angle_deg]')
            return
        self.link.write(f'SRV {int(m.data[0])} {m.data[1]:.1f}')

    def simple(self, line, key, res):
        if key == 'HOME':
            self.mock_pose = [0.0] * 6
        if self.mock:
            self.link.write(line)
            res.success, res.message = True, f'mock {line}'
            return res
        self.ack[key].clear()
        if not self.link.write(line):
            res.success, res.message = False, 'serial link down'
            return res
        ok = self.ack[key].wait(self.get_parameter('ack_timeout_s').value)
        res.success, res.message = ok, 'ACK' if ok else 'no ACK from ESP32'
        return res

    # ---- ESP32 -> ROS
    def on_line(self, raw):
        p = raw.split()
        if p[0] == 'POS' and len(p) == 7:
            v = [float(x) for x in p[1:]]
            self.pose = [v[0] / MM, v[1] / MM, v[2] / MM, v[3] / DEG, v[4] / DEG, v[5] / DEG]
            self.last_pos = self.get_clock().now()
            self.publish_pose(self.pose)
        elif p[0] == 'ACK' and len(p) > 1 and p[1] in self.ack:
            self.ack[p[1]].set()
        elif p[0] == 'ERR':
            self.get_logger().error(f'ESP32: {raw}')
        elif p[0] == 'READY':
            self.get_logger().info('ESP32 hexapod ready')
            self.on_connect()

    def publish_pose(self, v):
        m = Pose6D()
        m.header.stamp = self.get_clock().now().to_msg()
        m.surge, m.sway, m.heave, m.roll, m.pitch, m.yaw = [float(x) for x in v]
        self.pub.publish(m)

    def tick(self):
        if self.mock:
            self.publish_pose(self.mock_pose)
            return
        if self.last_pos is None or \
                (self.get_clock().now() - self.last_pos).nanoseconds / 1e9 > self.get_parameter('link_timeout_s').value:
            self.get_logger().warn('ESP32 hexapod: no POS (link lost or servos not enabled)',
                                   throttle_duration_sec=3.0)


def main():
    if os.environ.get("ORTHO_LEGACY_HARDWARE") != "1":
        print("Ancien esp32_bridge_node désactivé : le contrôleur orthoalign_live est seul "
              "propriétaire du port ESP32. Pour un essai legacy explicite : "
              "ORTHO_LEGACY_HARDWARE=1 ros2 run orthoalign_core esp32_bridge_node", file=sys.stderr)
        return
    rclpy.init()
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    finally:
        node.link.close()
        node.destroy_node()
        rclpy.shutdown()
