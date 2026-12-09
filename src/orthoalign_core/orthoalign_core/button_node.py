"""button_node: 3 physical buttons (start / reset / stop) -> /ortho/button.

Buttons are wired pull-up: released = HIGH, pressed = LOW.
Backends:
  - 'jetson': real GPIO via Jetson.GPIO (on the Jetson)
  - 'sim'   : no hardware; type commands on /ortho/button_sim (dev on PC)
Only the START button is a human validation at this stage.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from .qos import RELIABLE_QOS

BUTTONS = ('START', 'RESET', 'STOP')


class JetsonGpioBackend:
    def __init__(self, pins: dict):
        import Jetson.GPIO as GPIO  # only available on the Jetson
        self.GPIO = GPIO
        self.pins = pins
        GPIO.setmode(GPIO.BOARD)  # pin numbering = physical board pins
        for pin in pins.values():
            GPIO.setup(pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)

    def read_pressed(self, name: str) -> bool:
        return self.GPIO.input(self.pins[name]) == self.GPIO.LOW

    def close(self):
        self.GPIO.cleanup()


class ButtonNode(Node):
    def __init__(self):
        super().__init__('button_node')
        self.declare_parameter('backend', 'sim')          # 'sim' | 'jetson'
        self.declare_parameter('poll_hz', 100.0)
        self.declare_parameter('debounce_ms', 50)
        self.declare_parameter('start_pin', -1)           # TBD (board numbering)
        self.declare_parameter('reset_pin', -1)           # TBD
        self.declare_parameter('stop_pin', -1)            # TBD

        self.pub = self.create_publisher(String, '/ortho/button', RELIABLE_QOS)
        self.debounce_s = self.get_parameter('debounce_ms').value / 1000.0
        self.backend_name = self.get_parameter('backend').value
        self.backend = None
        self.stable = {b: False for b in BUTTONS}   # debounced state (True = pressed)
        self.last_raw = {b: False for b in BUTTONS}
        self.last_change = {b: self.get_clock().now() for b in BUTTONS}

        if self.backend_name == 'jetson':
            pins = {
                'START': self.get_parameter('start_pin').value,
                'RESET': self.get_parameter('reset_pin').value,
                'STOP': self.get_parameter('stop_pin').value,
            }
            if any(p < 0 for p in pins.values()):
                raise RuntimeError('GPIO pins not configured in params.yaml')
            self.backend = JetsonGpioBackend(pins)
            self.create_timer(1.0 / self.get_parameter('poll_hz').value, self.poll)
        else:
            self.create_subscription(String, '/ortho/button_sim', self.on_sim, RELIABLE_QOS)
            self.get_logger().info(
                'SIM backend: ros2 topic pub --once /ortho/button_sim std_msgs/String "{data: START}"')

    def poll(self):
        now = self.get_clock().now()
        for name in BUTTONS:
            raw = self.backend.read_pressed(name)
            if raw != self.last_raw[name]:
                self.last_raw[name] = raw
                self.last_change[name] = now
            stable_for = (now - self.last_change[name]).nanoseconds / 1e9
            if stable_for >= self.debounce_s and raw != self.stable[name]:
                self.stable[name] = raw
                if raw:  # emit on press only
                    self.emit(name)

    def on_sim(self, msg: String):
        name = msg.data.strip().upper()
        if name in BUTTONS:
            self.emit(name)
        else:
            self.get_logger().warn(f'Unknown button "{msg.data}"')

    def emit(self, name: str):
        self.pub.publish(String(data=name))
        self.get_logger().info(f'Button pressed: {name}')


def main():
    rclpy.init()
    node = ButtonNode()
    try:
        rclpy.spin(node)
    finally:
        if node.backend:
            node.backend.close()
        node.destroy_node()
        rclpy.shutdown()
