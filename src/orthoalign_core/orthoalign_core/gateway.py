import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from fastapi import FastAPI
from pydantic import BaseModel
import uvicorn
import threading
import requests
from datetime import datetime, timezone

from orthoalign_interfaces.action import Align
from orthoalign_interfaces.srv import Decision
from orthoalign_interfaces.msg import Pose6D
from std_msgs.msg import String

# --- Configuration des Webhooks (À CHANGER PLUS TARD) ---
WEBHOOK_WF1 = "https://stg-orch-api.abafusion.ai/webhook/webhook-froxusu60s54c5g0xw6poqhf/test"
WEBHOOK_WF2 = "https://stg-orch-api.abafusion.ai/webhook/webhook-lcnpchr5pbm6k3akhuziuqc1/test"
WEBHOOK_WF3 = "https://stg-orch-api.abafusion.ai/webhook/webhook-bomt6fd6imeng1z5itwkj7gf/wf"
WEBHOOK_WF4 = "https://stg-orch-api.abafusion.ai/webhook/webhook-sg1dk7jh6m0nqb9pdcmag3zi/FINALE"

def now_iso():
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"

class SessionRequest(BaseModel):
    trial_id: str
    max_iterations: int = 10

class DecisionRequest(BaseModel):
    decision: str # "VALIDER", "REJETER", "ANNULER"

# --- Nœud ROS 2 ---
class GatewayNode(Node):
    def __init__(self):
        super().__init__('gateway_node')
        self.action_client = ActionClient(self, Align, '/ortho/align')
        self.decision_client = self.create_client(Decision, '/ortho/decision')
        self.button_pub = self.create_publisher(String, '/ortho/button', 10)
        
        # État interne pour construire les payloads
        self.session_id = None
        self.plan_id = "PLAN-001"
        self.current_pose = {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0}
        self.target_pose = {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0}
        
        # Écoute de l'état de la machine pour WF1 / WF2
        self.create_subscription(String, '/ortho/state', self.on_state_change, 10)
        # Écoute de la pose réelle pour WF3
        self.create_subscription(Pose6D, '/ortho/pose_state', self.on_pose_state, 10)

    def send_webhook(self, url, payload):
        try:
            # On utilise un thread pour ne pas bloquer ROS 2
            threading.Thread(target=requests.post, args=(url,), kwargs={"json": payload, "timeout": 2.0}, daemon=True).start()
            self.get_logger().info(f'Webhook envoyé à {url}')
        except Exception as e:
            self.get_logger().error(f'Erreur webhook: {e}')

    def on_pose_state(self, msg):
        self.current_pose = {
            "x": msg.surge * 1000, # m -> mm
            "y": msg.sway * 1000,
            "z": msg.heave * 1000,
            "roll": msg.roll * 57.2958,
            "pitch": msg.pitch * 57.2958,
            "yaw": msg.yaw * 57.2958
        }

    def on_state_change(self, msg):
        state = msg.data
        self.get_logger().info(f'State: {state}')
        
        if state == 'WAIT_START':
            # On génère le WF1 SESSION_STARTED dès qu'on prépare un essai
            wf1_payload = {
                "session_id": self.session_id or "ORTHO-UNKNOWN",
                "event_type": "SESSION_STARTED",
                "source": "physical_button",
                "device_id": "ESP32-001",
                "start_timestamp": now_iso(),
                "session_status": "INITIALIZED",
                "acquisition_status": "NOT_STARTED",
                "created_at": now_iso(),
                "validation_status": "VALID",
                "validation_message": "Session data validated successfully"
            }
            self.send_webhook(WEBHOOK_WF1, wf1_payload)
            
        elif state == 'WAIT_DECISION':
            # On génère le WF2 (plan en attente de validation)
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
                        "target_position": self.target_pose, # Mis à jour par le plan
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
            self.send_webhook(WEBHOOK_WF2, wf2_payload)

    def send_align_goal(self, trial_id, max_iterations):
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
        # On génère le WF4 (Rapport Final)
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
        self.send_webhook(WEBHOOK_WF4, wf4_payload)

    def feedback_callback(self, feedback_msg):
        fb = feedback_msg.feedback
        # Mise à jour de la cible pour le WF2 (si on est en cours de planif)
        self.target_pose = {
            "x": fb.target_position.surge * 1000,
            "y": fb.target_position.sway * 1000,
            "z": fb.target_position.heave * 1000,
            "roll": fb.target_position.roll * 57.2958,
            "pitch": fb.target_position.pitch * 57.2958,
            "yaw": fb.target_position.yaw * 57.2958
        }
        # On génère le WF3 (Feedback par cycle)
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
                "x": fb.actual_position.surge * 1000,
                "y": fb.actual_position.sway * 1000,
                "z": fb.actual_position.heave * 1000,
                "yaw": fb.actual_position.yaw * 57.2958,
                "pitch": fb.actual_position.pitch * 57.2958,
                "roll": fb.actual_position.roll * 57.2958
            }
        }
        self.send_webhook(WEBHOOK_WF3, wf3_payload)

    def press_start(self):
        msg = String()
        msg.data = 'START'
        self.button_pub.publish(msg)
        self.get_logger().info('START pressé virtuellement')

    def send_decision(self, decision_str):
        mapping = {"VALIDER": "VALIDER", "REJETER": "REJETER", "ANNULER": "ANNULER", "VALIDATE": "VALIDER", "REJECT": "REJETER", "CANCEL": "ANNULER"}
        ros_decision = mapping.get(decision_str.upper(), "REJETER")
        
        if not self.decision_client.wait_for_service(timeout_sec=2.0):
            return False, "Service non disponible"
            
        req = Decision.Request()
        req.decision = ros_decision
        self.decision_client.call_async(req)
        
        # Générer le WF2 de décision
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
        self.send_webhook(WEBHOOK_WF2, wf2_decision)
        return True, "Décision envoyée"

# --- FastAPI ---
app = FastAPI()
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
    node.session_id = req.trial_id
    # 1. On envoie D'ABORD le goal (le nœud passe en WAIT_START)
    success, msg = node.send_align_goal(req.trial_id, req.max_iterations)
    # 2. On attend un tout petit peu que le serveur d'action soit prêt
    import time
    time.sleep(0.5)
    # 3. Ensuite on envoie le START
    node.press_start()
    return {"status": "success" if success else "error", "message": msg}

@app.post("/api/decision")
def decision(req: DecisionRequest):
    success, msg = node.send_decision(req.decision)
    return {"status": "success" if success else "error", "message": msg}

@app.get("/api/status")
def status():
    return {"status": "running", "session_id": node.session_id if node else None}

def main():
    uvicorn.run(app, host="0.0.0.0", port=8000)

if __name__ == '__main__':
    main()