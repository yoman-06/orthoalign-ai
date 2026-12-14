import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from fastapi import FastAPI, Request
from pydantic import BaseModel
import uvicorn
import threading
import requests
import json  # <-- Ajouté
from datetime import datetime, timezone
from sensor_msgs.msg import Image  # <-- Ajouté
from fastapi.middleware.cors import CORSMiddleware
from orthoalign_interfaces.action import Align
from orthoalign_interfaces.srv import Decision
from orthoalign_interfaces.msg import Pose6D, OrthoError
from std_msgs.msg import String

# --- Configuration des Webhooks (F-Automation, staging) ---
# Surchargeable sans toucher au code :
#   ros2 run orthoalign_core gateway --ros-args -p webhook_wf1:=https://...
# WF2 existe en deux exemplaires : "from backend" (plan en attente, pousse par
# ce gateway) et "from digital twin" (decision humaine, declenchee depuis l'UI).
WEBHOOK_WF1 = "https://stg-orch-api.abafusion.ai/webhook/webhook-froxusu60s54c5g0xw6poqhf/test"
WEBHOOK_WF2 = "https://stg-orch-api.abafusion.ai/webhook/webhook-lcnpchr5pbm6k3akhuziuqc1/"
WEBHOOK_WF2_TWIN = "https://stg-orch-api.abafusion.ai/webhook/webhook-d6pf70a8pununhvrfcwbyacg/"
WEBHOOK_WF3 = "https://stg-orch-api.abafusion.ai/webhook/webhook-bomt6fd6imeng1z5itwkj7gf/wf"
WEBHOOK_WF4 = "https://stg-orch-api.abafusion.ai/webhook/webhook-sg1dk7jh6m0nqb9pdcmag3zi/"

def now_iso():
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"

class SessionRequest(BaseModel):
    trial_id: str
    max_iterations: int = 10

class DecisionRequest(BaseModel):
    decision: str

class GatewayNode(Node):
    def __init__(self):
        super().__init__('gateway_node')
        self.action_client = ActionClient(self, Align, '/ortho/align')
        self.decision_client = self.create_client(Decision, '/ortho/decision')
        self.button_pub = self.create_publisher(String, '/ortho/button', 10)
        
        # Publishers pour le Digital Twin (Web)
        self.pub_wf_session = self.create_publisher(String, '/ortho/workflow_session', 10)
        self.pub_wf_frames = self.create_publisher(String, '/ortho/workflow_frames', 10)
        # Reponses de F-Automation : le reste du systeme ROS peut s'y abonner.
        self.pub_workflow_response = self.create_publisher(String, '/ortho/workflow_response', 10)
        self.last_webhook_response = None
        self.wf1_started = False
        self.await_wait_start = False
        
        # Webhooks : valeurs par defaut ci-dessus, surchargeables en parametres ROS.
        self.wf1_url = self.declare_parameter('webhook_wf1', WEBHOOK_WF1).value
        self.wf2_url = self.declare_parameter('webhook_wf2', WEBHOOK_WF2).value
        self.wf2_twin_url = self.declare_parameter('webhook_wf2_twin', WEBHOOK_WF2_TWIN).value
        self.wf3_url = self.declare_parameter('webhook_wf3', WEBHOOK_WF3).value
        self.wf4_url = self.declare_parameter('webhook_wf4', WEBHOOK_WF4).value
        self.webhook_timeout_s = self.declare_parameter('webhook_timeout_s', 4.0).value

        self.session_id = None
        self.plan_id = "PLAN-001"
        self.current_pose = {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0}
        self.target_pose = {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0}
        self.frame_count = 0
        self.had_error = False
        self.acquisition_started = False
        self.camera_on = False
        self.frame_timer = None

        # Abonnements ROS 2
        self.create_subscription(String, '/ortho/state', self.on_state_change, 10)
        self.create_subscription(String, '/ortho/start_request', self.on_start_request, 10)
        self.create_subscription(String, '/ortho/acquisition_start', self.on_acquisition_start, 10)
        self.create_subscription(Pose6D, '/ortho/pose_state', self.on_pose_state, 10)
        self.create_subscription(Image, '/ortho/cam_top/image', self.on_image, 10) # Pour compter les frames
        self.create_subscription(OrthoError, '/ortho/error', self.on_perception_error, 10) # Pour les erreurs

    def on_webhook_response(self, source, payload):
        """Une reponse de workflow arrive : on la publie pour le reste du systeme."""
        msg = {"source": source, "payload": payload, "timestamp": now_iso()}
        self.last_webhook_response = msg
        self.pub_workflow_response.publish(String(data=json.dumps(msg)))
        self.get_logger().info(f'Reponse workflow [{source}] : {json.dumps(payload)[:240]}')

    def post_webhook_sync(self, url, payload, timeout=6.0):
        """Envoi bloquant : sert quand on attend une reponse (session_id de WF1)."""
        try:
            r = requests.post(url, json=payload, timeout=timeout,
                              headers={"X-Ortho-Source": "orthoalign-gateway"})
        except requests.RequestException as e:
            self.get_logger().error(f'Webhook injoignable ({url}): {e}')
            return None
        if r.status_code >= 400:
            self.get_logger().error(f'Webhook HTTP {r.status_code} : {r.text[:140]}')
            return None
        try:
            return r.json()
        except ValueError:
            return {"raw": r.text[:400]}

    def on_start_request(self, msg):
        """Start clique dans le digital twin, transmis par ROS (pas par HTTP)."""
        try:
            data = json.loads(msg.data) if msg.data else {}
        except ValueError:
            data = {}
        trial_id = data.get('trial_id') or msg.data or 'ORTHO-LOCAL'
        max_iterations = int(data.get('max_iterations', 5))
        ok, info = self.begin_session(trial_id, max_iterations)
        self.get_logger().info(f'Start ROS -> WF1 {info} ({ok})')

    def on_acquisition_start(self, msg):
        """La camera du digital twin vient de demarrer (bouton Focus ecran)."""
        self.camera_on = True
        self.get_logger().info('Camera du twin demarree')
        if self.session_id:
            self.send_acquisition_started()

    def begin_session(self, trial_id, max_iterations):
        """WF1 puis goal d'alignement ; le START part quand le noeud attend."""
        self.session_id = trial_id
        self.wf1_started = False
        self.acquisition_started = False
        self.await_wait_start = True
        session_id = self.send_wf1_session_started()
        if self.camera_on:
            # camera deja allumee avant le clic Start : l'acquisition commence.
            self.send_acquisition_started()
        return self.send_align_goal(session_id, max_iterations)

    def send_wf1_event(self, payload, label):
        """Envoie un evenement WF1 et pousse la sortie vers le twin."""
        reply = self.post_webhook_sync(self.wf1_url, payload)
        if reply and reply.get("valid", True):
            self.on_webhook_response(f'reply:{label}', reply)
            self.pub_wf_session.publish(String(data=json.dumps(reply)))
            return reply
        self.pub_wf_session.publish(String(data=json.dumps(payload)))
        return None

    def send_acquisition_started(self):
        """WF1 ACQUISITION_STARTED : la camera commence a fournir des images."""
        if self.acquisition_started or not self.session_id:
            return
        self.acquisition_started = True
        payload = {
            "event_type": "ACQUISITION_STARTED",
            "session_id": self.session_id,
            "stream_id": "VIDEO-001",
            "source": "camera_node",
            "device_id": "CAM-001",
            "stream_status": "ACTIVE",
            "timestamp": now_iso(),
        }
        self.get_logger().info('WF1 -> ACQUISITION_STARTED')

        def post():
            reply = self.send_wf1_event(payload, 'ACQUISITION_STARTED')
            if reply:
                self.get_logger().info(
                    f'WF1 <- acquisition_status {reply.get("acquisition_status")}')

        # thread : le callback image ne doit pas attendre un webhook.
        threading.Thread(target=post, daemon=True).start()

    def send_wf1_session_started(self):
        """WF1 entrant : SESSION_STARTED ; WF1 sortant : session_id a afficher."""
        if self.wf1_started:
            return self.session_id
        payload = {
            "event_type": "SESSION_STARTED",
            "source": "start_button",
            "timestamp": now_iso(),
            "device_id": "ESP32-001",
        }
        self.get_logger().info('WF1 -> SESSION_STARTED')
        reply = self.post_webhook_sync(self.wf1_url, payload)

        if reply and reply.get("session_id"):
            self.session_id = reply["session_id"]
            self.on_webhook_response('reply:SESSION_STARTED', reply)
            self.pub_wf_session.publish(String(data=json.dumps(reply)))
            self.get_logger().info(f'WF1 <- session_id {self.session_id}')
        else:
            if not self.session_id:
                self.session_id = 'ORTHO-' + now_iso()[:19].replace('-', '').replace(':', '').replace('T', '-')
            self.pub_wf_session.publish(String(data=json.dumps(payload)))
            self.get_logger().warn('WF1 sans reponse : identifiant de session garde localement')

        self.wf1_started = True
        return self.session_id

    def send_webhook(self, url, payload):
        """Envoi non bloquant, mais une erreur HTTP doit se voir dans les logs."""
        if not url:
            return
        event = payload.get('event_type', '?')

        def post():
            try:
                r = requests.post(url, json=payload, timeout=self.webhook_timeout_s)
            except requests.RequestException as e:
                self.get_logger().error(f'Webhook {event} injoignable: {e}')
                return
            if r.status_code >= 400:
                # Un webhook non enregistre repond 404 : sans ce log, il disparait.
                self.get_logger().error(
                    f'Webhook {event} -> HTTP {r.status_code} : {r.text[:160]}')
                return
            self.get_logger().debug(f'Webhook {event} -> HTTP {r.status_code}')
            # F-Automation peut repondre dans le corps de la requete (session id,
            # accuse, decision...) : cette reponse doit remonter dans ROS.
            if r.content:
                try:
                    self.on_webhook_response(f'reply:{event}', r.json())
                except ValueError:
                    self.on_webhook_response(f'reply:{event}', {'raw': r.text[:400]})

        threading.Thread(target=post, daemon=True).start()

    def on_image(self, msg):
        self.frame_count += 1
        if not self.acquisition_started:
            self.send_acquisition_started()
        if self.frame_count % 10 == 0: # Mise à jour toutes les 10 frames
            self.pub_wf_frames.publish(String(data=str(self.frame_count)))
            # Optionnel : Envoyer WF1 ACQUISITION_UPDATED toutes les X frames
            # self.send_webhook(self.wf1_url, {"event_type": "ACQUISITION_UPDATED", "frames": self.frame_count, ...})

    def on_perception_error(self, msg):
        if not msg.valid and not self.had_error:
            self.had_error = True
            wf1_error = {
                "valid": False,
                "event_type": "ACQUISITION_ERROR",
                "session_id": self.session_id or "ORTHO-UNKNOWN",
                "error_type": "STREAM_INTERRUPTED",
                "stream_status": "ERROR",
                "error_message": msg.reason,
                "error_timestamp": now_iso()
            }
            self.send_webhook(self.wf1_url, wf1_error)
            self.pub_wf_session.publish(String(data=json.dumps(wf1_error)))
        elif msg.valid and self.had_error:
            self.had_error = False
            wf1_resumed = {
                "valid": True,
                "event_type": "ACQUISITION_RESUMED",
                "session_id": self.session_id or "ORTHO-UNKNOWN",
                "stream_status": "ACTIVE",
                "error_status": "RESOLVED",
                "resumed_at": now_iso()
            }
            self.send_webhook(self.wf1_url, wf1_resumed)
            self.pub_wf_session.publish(String(data=json.dumps(wf1_resumed)))

    def on_pose_state(self, msg):
        self.current_pose = {
            "x": msg.surge * 1000, "y": msg.sway * 1000, "z": msg.heave * 1000,
            "roll": msg.roll * 57.2958, "pitch": msg.pitch * 57.2958, "yaw": msg.yaw * 57.2958
        }

    def on_state_change(self, msg):
        state = msg.data
        if state == 'WAIT_START':
            # Entree du bouton physique : WF1 SESSION_STARTED si ce n'est pas
            # deja fait par une demande de start (ROS ou HTTP).
            self.send_wf1_session_started()
            self.frame_count = 0 # Reset frame count
            if self.await_wait_start:
                # Le noeud est maintenant en attente : START peut etre publie
                # sans risquer d'etre ignore (l'ancien ordre START->goal bugait).
                self.await_wait_start = False
                self.press_start()
            
        elif state == 'WAIT_DECISION':
            # Envoi WF2 CORRECTION_PLAN_PENDING
            wf2_payload = {
                "success": True,
                "destination": "DIGITAL_TWIN",
                "payload": {
                    "event": "CORRECTION_PLAN_PENDING",
                    "source": "FUSION_AI",
                    "timestamp": now_iso(),
                    "validation": {"success": True, "status": "VALID", "message": "Correction plan validated successfully"},
                    "plan": {
                        "session_id": self.session_id,
                        "plan_id": self.plan_id,
                        "plan_status": "PENDING",
                        "current_position": self.current_pose,
                        "target_position": self.target_pose,
                        "proposed_movement": {
                            "delta_x": self.target_pose["x"] - self.current_pose["x"],
                            "delta_y": self.target_pose["y"] - self.current_pose["y"],
                            "delta_z": self.target_pose["z"] - self.current_pose["z"],
                            "delta_yaw": self.target_pose["yaw"] - self.current_pose["yaw"],
                            "delta_pitch": self.target_pose["pitch"] - self.current_pose["pitch"],
                            "delta_roll": self.target_pose["roll"] - self.current_pose["roll"]
                        }
                    }
                }
            }
            self.send_webhook(self.wf2_url, wf2_payload)

    def send_align_goal(self, trial_id, max_iterations):
        if trial_id:
            self.session_id = trial_id
        if not self.action_client.wait_for_server(timeout_sec=2.0):
            return False, "Action server non disponible"
        
        goal_msg = Align.Goal()
        goal_msg.trial_id = trial_id
        goal_msg.max_iterations = max_iterations
        
        send_goal_future = self.action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        send_goal_future.add_done_callback(self.goal_response_callback)
        return True, "Goal envoyé"

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            return
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        # Envoi WF4 FINAL_CORRECTION_COMPLETED
        wf4_payload = {
            "event": "FINAL_CORRECTION_COMPLETED",
            "session_id": self.session_id,
            "plan_id": self.plan_id,
            "cycle_id": 2,
            "timestamp": now_iso(),
            "coordinate_frame": "world",
            "position_unit": "mm",
            "angle_unit": "deg",
            "target_position": self.target_pose,
            "commanded_movement": {"delta_x": 0, "delta_y": 0, "delta_z": 0, "delta_yaw": 0, "delta_pitch": 0, "delta_roll": 0},
            "actual_position": self.current_pose,
            "execution_status": "COMPLETED" if result.success else "FAILED"
        }
        self.send_webhook(self.wf4_url, wf4_payload)

    def feedback_callback(self, feedback_msg):
        fb = feedback_msg.feedback
        self.target_pose = {
            "x": fb.target_position.surge * 1000, "y": fb.target_position.sway * 1000, "z": fb.target_position.heave * 1000,
            "roll": fb.target_position.roll * 57.2958, "pitch": fb.target_position.pitch * 57.2958, "yaw": fb.target_position.yaw * 57.2958
        }
        # Envoi WF3 FINAL_MEASUREMENTS
        wf3_payload = {
            "event": "FINAL_MEASUREMENTS",
            "session_id": self.session_id,
            "plan_id": self.plan_id,
            "cycle_id": fb.cycle_id,
            "timestamp": now_iso(),
            "coordinate_frame": "world",
            "position_unit": "mm",
            "angle_unit": "deg",
            "actual_position": {
                "x": fb.actual_position.surge * 1000, "y": fb.actual_position.sway * 1000, "z": fb.actual_position.heave * 1000,
                "yaw": fb.actual_position.yaw * 57.2958, "pitch": fb.actual_position.pitch * 57.2958, "roll": fb.actual_position.roll * 57.2958
            }
        }
        self.send_webhook(self.wf3_url, wf3_payload)

    def press_start(self):
        msg = String()
        msg.data = 'START'
        self.button_pub.publish(msg)

    def send_decision(self, decision_str):
        mapping = {"VALIDER": "VALIDER", "REJETER": "REJETER", "ANNULER": "ANNULER", "VALIDATE": "VALIDER", "REJECT": "REJETER", "CANCEL": "ANNULER"}
        ros_decision = mapping.get(decision_str.upper(), "REJETER")
        
        if not self.decision_client.wait_for_service(timeout_sec=2.0):
            return False, "Service non disponible"
            
        req = Decision.Request()
        req.decision = ros_decision
        self.decision_client.call_async(req)
        
        # Envoi WF2 HUMAN_DECISION
        wf2_decision = {
            "success": True,
            "status": "VALID",
            "message": "Human decision validated successfully",
            "event": "HUMAN_DECISION",
            "session_id": self.session_id,
            "plan_id": self.plan_id,
            "decision": decision_str.upper(),
            "operator_id": "OP-01",
            "timestamp": now_iso(),
            "comment": f"Decision {decision_str} from API"
        }
        self.send_webhook(self.wf2_twin_url, wf2_decision)
        return True, "Décision envoyée"

# --- FastAPI ---
app = FastAPI()
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],  # Autorise toutes les origines (pour le dev)
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)
node = None

@app.on_event("startup")
def startup():
    global node
    rclpy.init()
    node = GatewayNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

@app.on_event("shutdown")
def shutdown():
    global node
    if node:
        node.destroy_node()
    rclpy.shutdown()

@app.post("/api/start_session")
def start_session(req: SessionRequest):
    # Meme flux que le clic Start via ROS (/ortho/start_request).
    success, msg = node.begin_session(req.trial_id, req.max_iterations)
    return {"status": "success" if success else "error", "message": msg,
            "session_id": node.session_id}

@app.post("/api/decision")
def decision(req: DecisionRequest):
    success, msg = node.send_decision(req.decision)
    return {"status": "success" if success else "error", "message": msg}

@app.post("/api/webhook/{wf}")
async def webhook_callback(wf: str, request: Request):
    """F-Automation rappelle ce gateway : la reponse d'un workflow arrive ici."""
    try:
        payload = await request.json()
    except Exception:
        payload = {"raw": (await request.body()).decode("utf-8", "replace")[:1000]}
    if node is None:
        return {"received": False, "reason": "gateway not ready"}
    node.on_webhook_response(f'callback:{wf}', payload)
    return {"received": True, "wf": wf}

@app.get("/api/webhook/last")
def webhook_last():
    """Derniere reponse recue (utile pour le digital twin qui interroge l'API)."""
    return {"response": node.last_webhook_response if node else None}

@app.get("/api/status")
def status():
    return {"status": "running", "session_id": node.session_id if node else None}

def main():
    uvicorn.run(app, host="0.0.0.0", port=8000)