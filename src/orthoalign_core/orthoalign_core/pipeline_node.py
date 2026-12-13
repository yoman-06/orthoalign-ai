"""pipeline_node — mesure a la demande via le pipeline M3/M3T/M4 du collegue.

Le pipeline est lent (~70 s, M3 domine) : il n'est donc pas branche comme un
flux video. L'alignement demande explicitement une mesure :

    ros2 service call /ortho/measure std_srvs/srv/Trigger

Le noeud prend la derniere paire top/side recue, ecrit les images + pair.json,
lance le pipeline, convertit result.json en OrthoError et publie /ortho/error.
Un HOLD n'est pas une panne : l'erreur est publiee `valid=false` avec la raison.

Parametres :
    pipeline_root   racine du projet du collegue (defaut /home/sa3d/ortho-pipeline)
    pair_template   pair.json servant de modele (K, D, B_T_C)
    use_yolo        true : detection par le modele ONNX a chaque mesure
    px_per_m        conversion metres -> pixels (provisoire : 1000)
    invert_delta    inverse le signe de la correction (a ajuster sur banc)
    timeout_s       budget d'une mesure
    max_age_s       age maximal des images pour lancer une mesure
"""

from __future__ import annotations

import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from orthoalign_interfaces.msg import OrthoError

from . import pipeline_adapter as pa
from .qos import RELIABLE_QOS, SENSOR_QOS


class PipelineNode(Node):
    def __init__(self):
        super().__init__("pipeline_node")
        self.declare_parameter("pipeline_root", "/home/sa3d/ortho-pipeline")
        self.declare_parameter("pair_template", "")
        self.declare_parameter("top_topic", "/ortho/cam_top/image")
        self.declare_parameter("side_topic", "/ortho/cam_side/image")
        self.declare_parameter("use_yolo", True)
        self.declare_parameter("px_per_m", pa.PX_PER_M)
        self.declare_parameter("invert_delta", False)
        self.declare_parameter("timeout_s", 300.0)
        self.declare_parameter("max_age_s", 5.0)

        self.root = Path(self.get_parameter("pipeline_root").value)
        self.bridge = CvBridge()
        self.frames = {}
        self.frames_at = {}
        self.busy = False
        self._counter = 0

        cb = ReentrantCallbackGroup()
        self.create_subscription(Image, self.get_parameter("top_topic").value,
                                 lambda m: self._store("Top", m), SENSOR_QOS, callback_group=cb)
        self.create_subscription(Image, self.get_parameter("side_topic").value,
                                 lambda m: self._store("Side", m), SENSOR_QOS, callback_group=cb)

        self.pub_err = self.create_publisher(OrthoError, "/ortho/error", RELIABLE_QOS)
        self.pub_status = self.create_publisher(String, "/ortho/pipeline_status", RELIABLE_QOS)
        self.create_service(Trigger, "/ortho/measure", self.on_measure, callback_group=cb)

        self.get_logger().info(f'pipeline_node pret (racine {self.root})')

    # -- images
    def _store(self, view: str, msg: Image) -> None:
        self.frames[view] = msg
        self.frames_at[view] = time.monotonic()

    def _save(self, view: str, path: Path) -> bool:
        msg = self.frames.get(view)
        if msg is None:
            return False
        try:
            image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"image {view} illisible : {exc}")
            return False
        return bool(cv2.imwrite(str(path), image))

    # -- service
    def on_measure(self, request, response):
        del request
        if self.busy:
            response.success = False
            response.message = "mesure deja en cours"
            return response

        age = self.get_parameter("max_age_s").value
        now = time.monotonic()
        for view in pa.VIEWS:
            stamp = self.frames_at.get(view)
            if stamp is None:
                response.success = False
                response.message = f"aucune image {view} recue"
                return response
            if now - stamp > age:
                response.success = False
                response.message = f"image {view} trop ancienne ({now - stamp:.1f} s)"
                return response

        template = self.get_parameter("pair_template").value
        if not template or not Path(template).is_file():
            response.success = False
            response.message = "parametre pair_template manquant ou introuvable"
            return response

        self.busy = True
        try:
            ok, detail = self._measure(Path(template))
        except pa.PipelineError as exc:
            ok, detail = False, str(exc)
        except Exception as exc:  # noqa: BLE001
            ok, detail = False, f"{type(exc).__name__}: {exc}"
        finally:
            self.busy = False

        response.success = ok
        response.message = detail
        return response

    def _measure(self, template: Path):
        self._counter += 1
        pair_id = f"ROS_{time.strftime('%Y%m%d_%H%M%S')}_{self._counter:03d}"
        run_dir = self.root / "ros_runs" / pair_id
        run_dir.mkdir(parents=True, exist_ok=True)

        images = {}
        for view, name in (("Top", "top.jpg"), ("Side", "side.jpg")):
            path = run_dir / name
            if not self._save(view, path):
                raise pa.PipelineError(f"ecriture de l'image {view} impossible")
            images[view] = path

        self.pub_status.publish(String(data=f"measure:{pair_id}:running"))
        self.get_logger().info(f"mesure {pair_id} lancee (~70 s)")

        pair_json = pa.prepare_run(run_dir, template, images, pair_id, root=self.root)
        out_dir, code, output = pa.run_pipeline(
            self.root, pair_json,
            timeout_s=self.get_parameter("timeout_s").value,
            yolo=bool(self.get_parameter("use_yolo").value),
            log=self.get_logger().info)

        result = pa.load_result(out_dir)
        fields, reason = pa.result_to_error(
            result,
            px_per_m=float(self.get_parameter("px_per_m").value),
            invert=bool(self.get_parameter("invert_delta").value))

        err = OrthoError()
        err.header.stamp = self.get_clock().now().to_msg()
        err.header.frame_id = "P09"
        if fields is None:
            err.valid = False
            err.reason = reason[:200]
            self.get_logger().warn(f"mesure refusee : {reason[:120]}")
        else:
            err.valid = True
            err.reason = ""
            for key, value in fields.items():
                setattr(err, key, float(value))
            self.get_logger().info(
                "mesure OK : surge %.1f px, sway %.1f px, heave %.1f px"
                % (fields["surge_px"], fields["sway_px"], fields["heave_px"]))
        err.top_valid = True
        err.side_valid = True
        self.pub_err.publish(err)
        self.pub_status.publish(String(data=f"measure:{pair_id}:done:{result.get('status')}"))

        detail = f"{pair_id} en {out_dir.name} (code {code})"
        return (fields is not None), detail


def main(argv=None):
    rclpy.init(args=argv)
    node = PipelineNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
