"""panel_node: ESP32 'panel' (3 buttons + LEDs) <-> ROS 2. Replaces button_node.

ESP32 -> Jetson:  READY | HB (every 1 s) | BTN START|STOP|RESET   (debounced on the ESP32)
Jetson -> ESP32:  LED <GREEN|YELLOW|RED> <ON|OFF|BLINK>
Safety: if the panel heartbeat is lost, a STOP is published (nobody can press STOP anymore).
"""
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
from .qos import RELIABLE_QOS
from .serial_link import SerialLink

BUTTONS = ('START', 'STOP', 'RESET')
# state published by alignment_node -> LED pattern
STATE_LEDS = {
    'IDLE':          {'GREEN': 'ON',    'YELLOW': 'OFF',   'RED': 'OFF'},
    'WAIT_START':    {'GREEN': 'BLINK', 'YELLOW': 'OFF',   'RED': 'OFF'},
    'PLANNING':      {'GREEN': 'OFF',   'YELLOW': 'BLINK', 'RED': 'OFF'},
    'CHECKING':      {'GREEN': 'OFF',   'YELLOW': 'BLINK', 'RED': 'OFF'},
    'WAIT_DECISION': {'GREEN': 'OFF',   'YELLOW': 'BLINK', 'RED': 'OFF'},
    'EXECUTING':     {'GREEN': 'OFF',   'YELLOW': 'ON',    'RED': 'OFF'},
    'STOPPED':       {'GREEN': 'OFF',   'YELLOW': 'OFF',   'RED': 'ON'},
}


class PanelNode(Node):
    def __init__(self):
        super().__init__('panel_node')
        self.declare_parameter('port', '/dev/esp32_panel')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('mock', False)
        self.declare_parameter('hb_timeout_s', 3.0)
        self.declare_parameter('stop_on_link_loss', True)

        self.mock = self.get_parameter('mock').value
        self.state = 'IDLE'
        self.last_hb = None
        self.link_lost = False
        self.pub = self.create_publisher(String, '/ortho/button', RELIABLE_QOS)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/ortho/state', self.on_state, latched)
        self.create_subscription(String, '/ortho/button_sim', lambda m: self.emit(m.data.strip().upper()),
                                 RELIABLE_QOS)   # dev: simulate a press without hardware
        self.link = SerialLink(self.get_parameter('port').value, self.get_parameter('baud').value,
                               self.on_line, self.get_logger(), self.mock, self.send_leds)
        self.create_timer(0.5, self.watchdog)

    def emit(self, name):
        if name in BUTTONS:
            self.pub.publish(String(data=name))
            self.get_logger().info(f'button {name}')

    def on_line(self, raw):
        p = raw.split()
        if p[0] == 'BTN' and len(p) == 2:
            self.emit(p[1])
        elif p[0] in ('HB', 'READY'):
            self.last_hb = time.monotonic()
            if self.link_lost:
                self.link_lost = False
                self.get_logger().info('panel link back')
            if p[0] == 'READY':
                self.send_leds()

    def on_state(self, m):
        self.state = m.data
        self.send_leds()

    def send_leds(self):
        for led, mode in STATE_LEDS.get(self.state, STATE_LEDS['IDLE']).items():
            self.link.write(f'LED {led} {mode}')

    def watchdog(self):
        if self.mock or self.last_hb is None or self.link_lost:
            return
        if time.monotonic() - self.last_hb > self.get_parameter('hb_timeout_s').value:
            self.link_lost = True
            self.get_logger().error('panel heartbeat lost')
            if self.get_parameter('stop_on_link_loss').value:
                self.emit('STOP')


def main():
    if os.environ.get("ORTHO_LEGACY_HARDWARE") != "1":
        print("Ancien panel_node désactivé : le contrôleur orthoalign_live est seul "
              "propriétaire du matériel. Pour un essai legacy explicite : "
              "ORTHO_LEGACY_HARDWARE=1 ros2 run orthoalign_core panel_node", file=sys.stderr)
        return
    rclpy.init()
    node = PanelNode()
    try:
        rclpy.spin(node)
    finally:
        node.link.close()
        node.destroy_node()
        rclpy.shutdown()
