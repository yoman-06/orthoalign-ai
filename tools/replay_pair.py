#!/usr/bin/env python3
"""replay_pair — publie une paire d'images sur les topics camera, sans cameras.

Sert a tester pipeline_node / perception_node en labo :

    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 tools/replay_pair.py \
        --top  /home/sa3d/ortho-pipeline/data/demo/demo/test_0001_top.jpg \
        --side /home/sa3d/ortho-pipeline/data/demo/demo/test_0001_side.jpg

Puis, dans un autre terminal :

    ros2 service call /ortho/measure std_srvs/srv/Trigger
"""
import argparse
import time
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

# Meme profil que SENSOR_QOS du workspace : le noeud doit recevoir sans attendre.
QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 durability=DurabilityPolicy.VOLATILE)


class ReplayPair(Node):
    def __init__(self, top: Path, side: Path, rate: float, count: int):
        super().__init__("replay_pair")
        self.bridge = CvBridge()
        self.frames = {}
        for view, path in (("top", top), ("side", side)):
            image = cv2.imread(str(path))
            if image is None:
                raise SystemExit(f"image illisible : {path}")
            self.frames[view] = image
            self.get_logger().info(f"{view} : {path.name} {image.shape[1]}x{image.shape[0]}")

        self.pub_top = self.create_publisher(Image, "/ortho/cam_top/image", QOS)
        self.pub_side = self.create_publisher(Image, "/ortho/cam_side/image", QOS)
        self.remaining = count
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f"publication a {rate:.1f} Hz, {count} paires")

    def tick(self):
        if self.remaining <= 0:
            self.get_logger().info("termine")
            rclpy.shutdown()
            return
        stamp = self.get_clock().now().to_msg()
        for view, pub in (("top", self.pub_top), ("side", self.pub_side)):
            msg = self.bridge.cv2_to_imgmsg(self.frames[view], "bgr8")
            msg.header.stamp = stamp
            msg.header.frame_id = f"cam_{view}"
            pub.publish(msg)
        self.remaining -= 1


def main():
    parser = argparse.ArgumentParser(description="Rejoue une paire d'images sur les topics camera.")
    parser.add_argument("--top", type=Path, required=True)
    parser.add_argument("--side", type=Path, required=True)
    parser.add_argument("--rate", type=float, default=2.0)
    parser.add_argument("--count", type=int, default=30)
    args = parser.parse_args()

    rclpy.init()
    node = ReplayPair(args.top, args.side, args.rate, args.count)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
