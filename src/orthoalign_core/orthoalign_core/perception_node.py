"""perception_node: two synchronized views -> masks + fused 6-DOF /ortho/error. F-02, F-03."""
import numpy as np
import rclpy
import message_filters
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from orthoalign_interfaces.msg import OrthoError
from .qos import SENSOR_QOS, RELIABLE_QOS
from . import vision

FIELDS = ('surge_px', 'sway_px', 'heave_px', 'roll_rad', 'pitch_rad', 'yaw_rad')


class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')
        self.declare_parameter('top_topic', '/ortho/cam_top/image')
        self.declare_parameter('side_topic', '/ortho/cam_side/image')
        self.declare_parameter('sync_slop_s', 0.1)
        self.declare_parameter('require_both_views', True)
        self.bridge = CvBridge()

        self.pub_err = self.create_publisher(OrthoError, '/ortho/error', RELIABLE_QOS)
        self.pub_mask_top = self.create_publisher(Image, '/ortho/cam_top/mask', SENSOR_QOS)
        self.pub_mask_side = self.create_publisher(Image, '/ortho/cam_side/mask', SENSOR_QOS)

        sub_top = message_filters.Subscriber(self, Image, self.get_parameter('top_topic').value,
                                             qos_profile=SENSOR_QOS)
        sub_side = message_filters.Subscriber(self, Image, self.get_parameter('side_topic').value,
                                              qos_profile=SENSOR_QOS)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [sub_top, sub_side], 10, self.get_parameter('sync_slop_s').value)
        self.sync.registerCallback(self.on_pair)

    def on_pair(self, top: Image, side: Image):
        if top is None or side is None:
            return
        res = {}
        for view, msg, pub in (('top', top, self.pub_mask_top), ('side', side, self.pub_mask_side)):
            bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            m = vision.measure(bgr, view)
            res[view] = m
            if m is not None and m.get('mask') is not None:
                mm = self.bridge.cv2_to_imgmsg((m['mask'] * 255).astype(np.uint8), 'mono8')
                mm.header = msg.header
                pub.publish(mm)

        err = OrthoError()
        err.header = top.header
        err.top_valid = res['top'] is not None
        err.side_valid = res['side'] is not None
        ok = err.top_valid and err.side_valid if self.get_parameter('require_both_views').value \
            else (err.top_valid or err.side_valid)
        err.valid = bool(ok)
        if not ok:
            bad = [v for v in ('top', 'side') if res[v] is None]
            err.reason = 'no usable detection in view: ' + ', '.join(bad)
        else:
            for f in FIELDS:
                vals = [res[v][f] for v in ('top', 'side') if res[v] and f in res[v]]
                setattr(err, f, float(np.mean(vals)) if vals else 0.0)  # not measured -> 0
        self.pub_err.publish(err)


def main():
    rclpy.init()
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
