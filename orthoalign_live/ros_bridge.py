"""Pont ROS 2 en lecture seule vers la télémétrie du contrôleur OA6-P09.

Le contrôleur reste l'unique propriétaire du matériel. Ce processus lit son
endpoint HTTP (/api/telemetry) et publie les états sur ROS 2 ; il n'ouvre ni
port série ni caméra et n'accepte aucune commande moteur.

Topics publiés (les messages String sont des JSON documentés dans
docs/ARCHITECTURE_ROS2.md) :
  /ortho/twin/state                       std_msgs/String
  /ortho/system/state                     std_msgs/String
  /ortho/platform/pose_commanded          orthoalign_interfaces/Pose6D (m, rad)
  /ortho/platform/commanded               std_msgs/String (mm, deg)
  /ortho/servos/commanded                 std_msgs/String
  /ortho/rail/commanded                   std_msgs/String
  /ortho/bench/commanded                  std_msgs/String
  /ortho/vision/errors                    std_msgs/String
  /ortho/vision/keypoints                 std_msgs/String
  /ortho/cam_top/image/compressed         sensor_msgs/CompressedImage
  /ortho/cam_side/image/compressed        sensor_msgs/CompressedImage
  /ortho/vision/top/annotated/compressed  sensor_msgs/CompressedImage
  /ortho/vision/side/annotated/compressed sensor_msgs/CompressedImage
  /orthoalign/esp32_commanded             orthoalign_s7_interfaces/Esp32State (optionnel)

Unités : les messages Pose6D sont en mètres et radians (SI) ; les topics JSON
UI gardent les millimètres et degrés, comme le firmware. Les positions publiées
sont des consignes de trajectoire, jamais des mesures d'encodeur.
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
import urllib.error
import urllib.request
from typing import Any, Dict, Optional, Tuple

from .controller import iso_now

APP_NAME = "orthoalign_live_ros_bridge"
DEFAULT_API = "http://127.0.0.1:5000"


def q_to_si(q: list[float] | None) -> Optional[Tuple[float, float, float, float, float, float]]:
    """Convertit une consigne [mm, mm, mm, deg, deg, deg] en SI."""
    if not q or len(q) != 6 or any(value is None or not math.isfinite(float(value)) for value in q):
        return None
    return (float(q[0]) / 1000.0, float(q[1]) / 1000.0, float(q[2]) / 1000.0,
            math.radians(float(q[3])), math.radians(float(q[4])), math.radians(float(q[5])))


def ticks_to_us(ticks: list[int] | None) -> Optional[list[float]]:
    if not ticks or len(ticks) != 7:
        return None
    return [round(int(value) * 20000.0 / 4096.0, 3) for value in ticks]


def json_message(data: Dict[str, Any]) -> str:
    return json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


def _qos(depth: int, *, best_effort: bool = False) -> Any:
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(
        depth=depth,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.BEST_EFFORT if best_effort else ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class ApiReader:
    def __init__(self, base_url: str, timeout: float = 0.6) -> None:
        self.base = base_url.rstrip("/")
        self.timeout = timeout
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def get_json(self) -> Optional[Dict[str, Any]]:
        try:
            with self.opener.open(self.base + "/api/telemetry", timeout=self.timeout) as response:
                if response.status != 200:
                    return None
                return json.loads(response.read().decode("utf-8"))
        except (OSError, ValueError, urllib.error.URLError):
            return None

    def get_bytes(self, path: str) -> Optional[bytes]:
        try:
            with self.opener.open(self.base + path, timeout=self.timeout) as response:
                if response.status != 200:
                    return None
                content_type = response.headers.get("Content-Type", "")
                if not content_type.startswith("image/"):
                    return None
                return response.read()
        except (OSError, urllib.error.URLError):
            return None


class RosBridgeNode:
    def __init__(self, api_url: Optional[str] = None, *, images_fps: float = 2.0) -> None:
        from rclpy.node import Node
        from rclpy.qos import QoSProfile
        from std_msgs.msg import String

        class NodeImpl(Node):
            def __init__(inner) -> None:  # noqa: N805
                super().__init__(APP_NAME)

        self.node = NodeImpl()
        self.api_url = api_url or os.environ.get("ORTHO_ROS_BRIDGE_API",
                                                 os.environ.get("ORTHO_API_URL", DEFAULT_API))
        self.reader = ApiReader(self.api_url)
        self.node.get_logger().info(f"Lecture seule de {self.api_url}")
        self._warned = 0.0
        self._last_frame: Dict[str, Any] = {}
        self.String = String
        self.sensor_qos = _qos(2)
        self.image_qos = _qos(1, best_effort=True)
        self.pub_state = self.node.create_publisher(String, "/ortho/twin/state", self.sensor_qos)
        self.pub_system = self.node.create_publisher(String, "/ortho/system/state", self.sensor_qos)
        self.pub_platform = self.node.create_publisher(String, "/ortho/platform/commanded", self.sensor_qos)
        self.pub_servos = self.node.create_publisher(String, "/ortho/servos/commanded", self.sensor_qos)
        self.pub_rail = self.node.create_publisher(String, "/ortho/rail/commanded", self.sensor_qos)
        self.pub_bench = self.node.create_publisher(String, "/ortho/bench/commanded", self.sensor_qos)
        self.pub_errors = self.node.create_publisher(String, "/ortho/vision/errors", self.sensor_qos)
        self.pub_keypoints = self.node.create_publisher(String, "/ortho/vision/keypoints", self.sensor_qos)
        self.pose_pub = None
        try:
            from orthoalign_interfaces.msg import Pose6D
            self.pose_pub = self.node.create_publisher(Pose6D, "/ortho/platform/pose_commanded", self.sensor_qos)
            self.Pose6D = Pose6D
        except Exception as exc:  # noqa: BLE001
            self.node.get_logger().warn(f"orthoalign_interfaces/Pose6D indisponible : {exc}")
            self.Pose6D = None
        self.esp_pub = None
        try:
            from orthoalign_s7_interfaces.msg import Esp32State
            self.esp_pub = self.node.create_publisher(Esp32State, "/orthoalign/esp32_commanded", self.sensor_qos)
            self.Esp32State = Esp32State
        except Exception as exc:  # noqa: BLE001
            self.node.get_logger().warn(f"orthoalign_s7_interfaces/Esp32State indisponible : {exc}")
            self.Esp32State = None
        self.image_publishers = {}
        self.image_thread: Optional[threading.Thread] = None
        self.stop_images = threading.Event()
        self.images_fps = float(images_fps)
        self._setup_images()
        self.timer = self.node.create_timer(0.1, self.poll)

    def _setup_images(self) -> None:
        try:
            from sensor_msgs.msg import CompressedImage
        except Exception:
            return
        if self.images_fps <= 0:
            return
        self.CompressedImage = CompressedImage
        for topic in ("/ortho/cam_top/image/compressed", "/ortho/cam_side/image/compressed",
                      "/ortho/vision/top/annotated/compressed", "/ortho/vision/side/annotated/compressed"):
            self.image_publishers[topic] = self.node.create_publisher(
                CompressedImage, topic, self.image_qos)
        self.image_thread = threading.Thread(target=self._image_loop, name="ortho-ros-images", daemon=True)
        self.image_thread.start()

    def _image_loop(self) -> None:
        interval = 1.0 / max(0.1, self.images_fps)
        assets = (
            ("/ortho/cam_top/image/compressed", "/p09/live/0", "cam_top"),
            ("/ortho/cam_side/image/compressed", "/p09/live/1", "cam_side"),
            ("/ortho/vision/top/annotated/compressed", "/p09/ai/0", "cam_top"),
            ("/ortho/vision/side/annotated/compressed", "/p09/ai/1", "cam_side"),
        )
        while not self.stop_images.wait(interval):
            for topic, path, frame in assets:
                if self.stop_images.is_set():
                    return
                data = self.reader.get_bytes(path)
                if not data:
                    continue
                try:
                    message = self.CompressedImage()
                    message.header.stamp = self.node.get_clock().now().to_msg()
                    message.header.frame_id = frame
                    message.format = "jpeg"
                    message.data = data
                    self.image_publishers[topic].publish(message)
                except Exception as exc:  # noqa: BLE001
                    self.node.get_logger().warn(f"image {topic} : {exc}", throttle_duration_sec=5.0)

    def _publish_json(self, publisher: Any, payload: Dict[str, Any]) -> None:
        try:
            publisher.publish(self.String(data=json_message(payload)))
        except Exception as exc:  # noqa: BLE001
            self.node.get_logger().warn(f"publication JSON impossible : {exc}", throttle_duration_sec=5.0)

    def _stamp(self) -> Any:
        return self.node.get_clock().now().to_msg()

    def _publish_typed(self, state: Dict[str, Any]) -> None:
        q = state.get("q")
        if self.pose_pub is not None:
            si = q_to_si(q if isinstance(q, list) else None)
            if si is not None:
                message = self.Pose6D()
                message.header.stamp = self._stamp()
                message.header.frame_id = "p09_base"
                message.surge, message.sway, message.heave = si[:3]
                message.roll, message.pitch, message.yaw = si[3:]
                self.pose_pub.publish(message)
        if self.esp_pub is not None:
            rail_ticks = state.get("rail_ticks")
            message = self.Esp32State()
            message.header.stamp = self._stamp()
            message.header.frame_id = "p09_rail"
            link = state.get("link") or {}
            message.connected = bool(link.get("connected"))
            message.simulated = bool(state.get("synthetic"))
            message.armed = bool(state.get("armed"))
            message.busy = bool(state.get("busy"))
            message.s7_us = (round(int(rail_ticks) * 20000.0 / 4096.0)
                             if isinstance(rail_ticks, (int, float)) else -1)
            message.s7_mm = float("nan")
            message.carriage_max_mm = float("nan")
            message.detail = (
                f"Consigne S7 {state.get('rail')} deg · gap table {state.get('gap_mm')} mm · "
                "position linéaire non mesurée")
            self.esp_pub.publish(message)

    def poll(self) -> None:
        state = self.reader.get_json()
        if not state:
            now = time.monotonic()
            if now - self._warned > 3.0:
                self._warned = now
                self.node.get_logger().warn(f"télémétrie indisponible sur {self.api_url}")
            return
        self._last_frame = state
        session = state.get("session_id")
        sequence = state.get("sequence")
        self._publish_json(self.pub_state, state)
        system = {
            "schema": "orthoalign.system_state.v1",
            "timestamp": state.get("stamp_iso", iso_now()),
            "session_id": session,
            "sequence": sequence,
            "phase": state.get("phase"),
            "armed": state.get("armed"),
            "busy": state.get("busy"),
            "stop": state.get("stop"),
            "source": state.get("source"),
            "synthetic": state.get("synthetic", False),
            "firmware": state.get("protocol"),
            "esp32_connected": (state.get("link") or {}).get("connected"),
            "cameras_live": state.get("live"),
            "camera_mode_ok": (state.get("cameras") or {}).get("mode_ok"),
            "vision_ready": (state.get("vision") or {}).get("ready"),
            "vision_backend": (state.get("vision") or {}).get("backend"),
            "vision_device": (state.get("vision") or {}).get("device"),
            "gpu_available": (state.get("vision") or {}).get("gpu_available"),
            "gpu_active": (state.get("vision") or {}).get("gpu_active", False),
            "note": state.get("note"),
            "measured": False,
        }
        self._publish_json(self.pub_system, system)
        if state.get("q") is not None:
            self._publish_json(self.pub_platform, {
                "schema": "orthoalign.platform_commanded.v1",
                "timestamp": state.get("stamp_iso", iso_now()),
                "session_id": session, "sequence": sequence,
                "q_mm_deg": state.get("q"),
                "source": state.get("pose_source"),
                "measured": False,
            })
        self._publish_json(self.pub_servos, {
            "schema": "orthoalign.servos_commanded.v1",
            "timestamp": state.get("stamp_iso", iso_now()),
            "session_id": session, "sequence": sequence,
            "ticks": state.get("ticks"),
            "us": ticks_to_us(state.get("ticks")),
            "rail_ticks": state.get("rail_ticks"),
            "source": "consignes firmware OA6-P09",
            "measured": False,
        })
        self._publish_json(self.pub_rail, {
            "schema": "orthoalign.rail_commanded.v1",
            "timestamp": state.get("stamp_iso", iso_now()),
            "session_id": session, "sequence": sequence,
            "angle_deg": state.get("rail"),
            "direction": state.get("rail_direction"),
            "gap_mm": state.get("gap_mm"),
            "gap_source": "table_calibration_interpolee",
            "rail_ticks": state.get("rail_ticks"),
            "measured": False,
        })
        self._publish_json(self.pub_bench, {
            "schema": "orthoalign.bench_commanded.v1",
            "timestamp": state.get("stamp_iso", iso_now()),
            "session_id": session, "sequence": sequence,
            "phase": state.get("phase"), "armed": state.get("armed"),
            "q_mm_deg": state.get("q"), "rail_deg": state.get("rail"),
            "percent": state.get("percent"),
            "target_mm_deg": state.get("target"),
            "note": state.get("note"),
            "measured": False,
        })
        features = state.get("features") or []
        self._publish_json(self.pub_errors, {
            "schema": "orthoalign.vision_errors.v1",
            "timestamp": state.get("stamp_iso", iso_now()),
            "session_id": session, "sequence": sequence,
            "age_s": state.get("analysis_age_s"),
            "units": ["px", "px", "deg"],
            "views": [{
                "view": item.get("view"), "s": item.get("s"), "valid": item.get("valid"),
                "confidence": item.get("confidence"), "message": item.get("message"),
            } for item in features],
            "source": "YOLO SEG + OpenCV",
            "measured": True,
        })
        self._publish_json(self.pub_keypoints, {
            "schema": "orthoalign.vision_keypoints.v1",
            "timestamp": state.get("stamp_iso", iso_now()),
            "session_id": session, "sequence": sequence,
            "views": [{
                "view": item.get("view"), "tips": item.get("tips"),
                "keypoints": item.get("keypoints", []), "axes": item.get("axes", []),
                "confidence": item.get("confidence"),
            } for item in features],
            "units": "pixels image 960x540",
            "source": "YOLO SEG + OpenCV",
            "measured": True,
        })
        self._publish_typed(state)

    def close(self) -> None:
        self.stop_images.set()
        if self.image_thread is not None:
            self.image_thread.join(timeout=1.0)
        try:
            self.node.destroy_node()
        except Exception:
            pass


def main(argv: Optional[list[str]] = None) -> int:
    import argparse
    parser = argparse.ArgumentParser(description="Pont ROS 2 lecture seule OrthoAlign")
    parser.add_argument("--api", default=os.environ.get("ORTHO_ROS_BRIDGE_API",
                                                       os.environ.get("ORTHO_API_URL", DEFAULT_API)))
    parser.add_argument("--image-fps", type=float, default=float(os.environ.get("ORTHO_ROS_IMAGE_FPS", "2")))
    args = parser.parse_args(argv)
    try:
        import rclpy
    except Exception as exc:  # noqa: BLE001
        print(f"rclpy indisponible : {exc}")
        return 1
    rclpy.init()
    node = None
    try:
        node = RosBridgeNode(args.api, images_fps=args.image_fps)
        from rclpy.executors import MultiThreadedExecutor
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node.node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
