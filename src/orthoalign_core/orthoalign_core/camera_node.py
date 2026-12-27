"""camera_node: one USB camera -> image topic. Run twice (cam_top, cam_side). F-01."""
import os
import sys

import cv2
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from .qos import SENSOR_QOS


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        self.declare_parameter('device_index', 0)
        self.declare_parameter('image_topic', '/ortho/cam_top/image')
        self.declare_parameter('frame_id', 'cam_top')
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 15.0)

        idx = self.get_parameter('device_index').value
        self.cap = cv2.VideoCapture(idx)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.get_parameter('width').value)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.get_parameter('height').value)
        if not self.cap.isOpened():
            self.get_logger().error(f'USB camera {idx} cannot be opened')
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, self.get_parameter('image_topic').value, SENSOR_QOS)
        self.create_timer(1.0 / self.get_parameter('fps').value, self.tick)

    def tick(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('Camera stream lost', throttle_duration_sec=2.0)
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter('frame_id').value
        self.pub.publish(msg)


def main():
    if os.environ.get("ORTHO_LEGACY_HARDWARE") != "1":
        print("Ancien camera_node désactivé : le contrôleur orthoalign_live est seul "
              "propriétaire des caméras. Pour un essai legacy explicite : "
              "ORTHO_LEGACY_HARDWARE=1 ros2 run orthoalign_core camera_node", file=sys.stderr)
        return
    rclpy.init()
    node = CameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.cap.release()
        node.destroy_node()
        rclpy.shutdown()
