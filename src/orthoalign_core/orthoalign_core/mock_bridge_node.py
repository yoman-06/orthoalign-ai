# Crée ce fichier : src/orthoalign_core/orthoalign_core/mock_bridge_node.py
import rclpy
from rclpy.node import Node
from orthoalign_interfaces.msg import Pose6D
from .qos import RELIABLE_QOS

class MockBridge(Node):
    def __init__(self):
        super().__init__('mock_bridge_node')
        self.current_pose = [0.0] * 6
        self.pub = self.create_publisher(Pose6D, '/ortho/pose_state', RELIABLE_QOS)
        self.create_subscription(Pose6D, '/ortho/pose_command', self.on_cmd, RELIABLE_QOS)
        self.create_timer(0.1, self.publish_pose)

    def on_cmd(self, msg):
        # On applique instantanément la commande (simulation parfaite)
        self.current_pose = [msg.surge, msg.sway, msg.heave, msg.roll, msg.pitch, msg.yaw]
        self.get_logger().info(f'[Mock Bridge] Reçu commande: sway={msg.sway:.4f}')

    def publish_pose(self):
        m = Pose6D()
        m.header.stamp = self.get_clock().now().to_msg()
        m.surge, m.sway, m.heave, m.roll, m.pitch, m.yaw = self.current_pose
        self.pub.publish(m)

def main():
    rclpy.init()
    node = MockBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()