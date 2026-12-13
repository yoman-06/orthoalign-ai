import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image
from orthoalign_interfaces.msg import OrthoError, Pose6D
import threading
import time

class MockTester(Node):
    def __init__(self):
        super().__init__('mock_tester')
        self.pub_img = self.create_publisher(Image, '/ortho/cam_top/image', 10)
        self.pub_error = self.create_publisher(OrthoError, '/ortho/error', 10)
        self.pub_pose = self.create_publisher(Pose6D, '/ortho/pose_state', 10)
        
        self.frame_id = 0
        self.create_timer(0.1, self.send_image) # 10 FPS
        self.create_timer(0.5, self.send_error) # Erreur toutes les 0.5s
        self.create_timer(0.1, self.send_pose)  # Position
        
        self.error_counter = 0

    def send_image(self):
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height = 480
        msg.width = 640
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = 640 * 3
        msg.data = bytes([0] * (640 * 480 * 3)) # Image noire
        self.pub_img.publish(msg)
        self.frame_id += 1

    def send_error(self):
        msg = OrthoError()
        msg.header.stamp = self.get_clock().now().to_msg()
        
        # Simuler une erreur (valide) et parfois invalide pour tester WF1 Error/Resumed
        self.error_counter += 1
        if self.error_counter % 10 == 0:
            msg.valid = False
            msg.reason = "Stream interrupted"
        else:
            msg.valid = True
            msg.surge_px = 10.0
            msg.sway_px = -5.0
            msg.top_valid = True
            msg.side_valid = True
            
        self.pub_error.publish(msg)

    def send_pose(self):
        msg = Pose6D()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.surge = 0.0
        msg.sway = 0.0
        msg.heave = 0.0
        msg.roll = 0.0
        msg.pitch = 0.0
        msg.yaw = 0.0
        self.pub_pose.publish(msg)

def main():
    rclpy.init()
    node = MockTester()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()