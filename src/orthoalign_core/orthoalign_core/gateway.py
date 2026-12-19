import importlib
import os
import subprocess
import sys
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from fastapi import FastAPI, Request
from pydantic import BaseModel
import uvicorn
import threading
import time
import requests
import json  # <-- Ajouté
from datetime import datetime, timezone
from sensor_msgs.msg import Image  # <-- Ajouté
from fastapi.middleware.cors import CORSMiddleware
from orthoalign_interfaces.action import Align
from orthoalign_interfaces.srv import Decision
from orthoalign_interfaces.msg import Pose6D, OrthoError, Plan6D
from std_msgs.msg import String
from . import measurement_bridge as measurement_bridge

# --- Configuration des Webhooks (F-Automation, staging) ---
# Surchargeable sans toucher au code :
#   ros2 run orthoalign_core gateway --ros-args -p webhook_wf1:=https://...
# WF2 existe en deux exemplaires : "from backend" (plan en attente, pousse par
# ce gateway) et "from digital twin" (decision humaine, declenchee depuis l'UI).
WEBHOOK_WF1 = "https://stg-orch-api.abafusion.ai/webhook/webhook-froxusu60s54c5g0xw6poqhf/test"
WEBHOOK_WF2 = "https://stg-orch-api.abafusion.ai/webhook/webhook-lcnpchr5pbm6k3akhuziuqc1/test"
WEBHOOK_WF2_TWIN = "https://stg-orch-api.abafusion.ai/webhook/webhook-d6pf70a8pununhvrfcwbyacg/test2"
WEBHOOK_WF3 = "https://stg-orch-api.abafusion.ai/webhook/webhook-bomt6fd6imeng1z5itwkj7gf/wf"
WEBHOOK_WF4 = "https://stg-orch-api.abafusion.ai/webhook/webhook-sg1dk7jh6m0nqb9pdcmag3zi/FINALE"

def now_iso():
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"

class SessionRequest(BaseModel):
    trial_id: str
    max_iterations: int = 10
    mode: str = 'simulation'
    random_fracture: bool = False
    fracture_seed: int | None = None

class DecisionRequest(BaseModel):
    decision: str

class GatewayNode(Node):
    def __init__(self):
        super().__init__('gateway_node')
        self.action_client = ActionClient(self, Align, '/ortho/align')
        self.active_goal_handle = None
        self.decision_client = self.create_client(Decision, '/ortho/decision')
        self.button_pub = self.create_publisher(String, '/ortho/button', 10)
        
        # Publishers pour le Digital Twin (Web)
        self.pub_wf_session = self.create_publisher(String, '/ortho/workflow_session', 10)
        self.pub_wf_frames = self.create_publisher(String, '/ortho/workflow_frames', 10)
        # Reponses de F-Automation : le reste du systeme ROS peut s'y abonner.
        self.pub_workflow_response = self.create_publisher(String, '/ortho/workflow_response', 10)
        # Messages de simulation (plan + trajectoire de la maquette).
        self.pub_simulation = self.create_publisher(String, '/ortho/simulation', 10)
        self.last_webhook_response = None
        self.wf1_started = False
        self._wf1_start_seq = 0
        self.await_wait_start = False
        self.session_mode = 'simulation'
        self._wf2_plan_sent = False
        self._sim_plan = None
        self._sim_executing = False
        self._sim_token = 0
        self._sim_state = 'idle'
        self._plan_seq = 0
        default_sim = self._default_sim_script()
        self.sim_script = Path(str(self.declare_parameter('simulation_script', str(default_sim)).value))
        self.real_runs_root = Path(str(self.declare_parameter(
            'real_runs_root', str(measurement_bridge.DEFAULT_RUNS_ROOT)).value))
        
        # Webhooks : valeurs par defaut ci-dessus, surchargeables en parametres ROS.
        self.wf1_url = self.declare_parameter('webhook_wf1', WEBHOOK_WF1).value
        self.wf2_url = self.declare_parameter('webhook_wf2', WEBHOOK_WF2).value
        self.wf2_twin_url = self.declare_parameter('webhook_wf2_twin', WEBHOOK_WF2_TWIN).value
        self.wf3_url = self.declare_parameter('webhook_wf3', WEBHOOK_WF3).value
        self.wf4_url = self.declare_parameter('webhook_wf4', WEBHOOK_WF4).value
        self.webhook_timeout_s = self.declare_parameter('webhook_timeout_s', 4.0).value

        self.session_id = None
        self.local_session_fallback = False
        self.plan_id = "PLAN-001"
        self.current_pose = {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0}
        self.target_pose = {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0}
        self.frame_count = 0
        self.had_error = False
        self.acquisition_started = False
        self.camera_on = False
        self.frame_timer = None
        self.acquisition_started_at = 0.0
        self.frames_received = 0
        self.fps = 0.0
        self._last_image_time = None
        self.last_frame_ts = None
        self.last_frame_timestamp = None
        self.stream_error = False
        self.stream_error_id = None
        self.session_completed = False
        self.acquisition_update_s = self.declare_parameter('acquisition_update_s', 2.0).value
        self.stream_timeout_s = self.declare_parameter('stream_timeout_s', 3.0).value
        self.last_acq_update = 0.0

        # Abonnements ROS 2
        self.create_subscription(String, '/ortho/state', self.on_state_change, 10)
        self.create_subscription(Plan6D, '/ortho/plan', self.on_plan, 10)
        self.create_subscription(String, '/ortho/start_request', self.on_start_request, 10)
        self.create_subscription(String, '/ortho/acquisition_start', self.on_acquisition_start, 10)
        self.create_subscription(String, '/ortho/acquisition_stop', self.on_acquisition_stop, 10)
        self.create_subscription(Pose6D, '/ortho/pose_state', self.on_pose_state, 10)
        self.create_subscription(Image, '/ortho/cam_top/image', self.on_image, 10) # Pour compter les frames
        self.create_subscription(OrthoError, '/ortho/error', self.on_perception_error, 10) # Pour les erreurs
        self.create_subscription(String, '/ortho/acquisition_frames', self.on_acquisition_frames, 10)
        self.create_subscription(String, '/ortho/decision_request', self.on_decision_request, 10)
        self.create_subscription(String, '/ortho/button', self.on_button, 10)
        # horloge unique : ACQUISITION_UPDATED periodique + surveillance du flux
        self.create_timer(1.0, self.on_tick)

    def on_webhook_response(self, source, payload):
        """Une reponse de workflow arrive : on la publie pour le reste du systeme."""
        data = payload
        if isinstance(payload, dict) and isinstance(payload.get('payload'), dict):
            data = payload['payload']
        if self.local_session_fallback and isinstance(data, dict) and data.get('session_id'):
            self.session_id = str(data['session_id'])
            self.local_session_fallback = False
            self.get_logger().info(f'Session workflow adoptee : {self.session_id}')
        msg = {"source": source, "payload": payload, "timestamp": now_iso()}
        self.last_webhook_response = msg
        self.pub_workflow_response.publish(String(data=json.dumps(msg)))
        self.get_logger().info(f'Reponse workflow [{source}] : {json.dumps(payload)[:240]}')

    def post_webhook_sync(self, url, payload, timeout=6.0, quiet=False):
        """Envoi bloquant : sert quand on attend une reponse (session_id de WF1)."""
        try:
            r = requests.post(url, json=payload, timeout=timeout,
                              headers={"X-Ortho-Source": "orthoalign-gateway"})
        except requests.RequestException as e:
            if not quiet:
                self.get_logger().error(f'Webhook injoignable ({url}): {e}')
            return None
        if r.status_code >= 400:
            if not quiet:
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
        mode = str(data.get('mode', 'simulation') or 'simulation').strip().lower()
        random_fracture = bool(data.get('random_fracture', False))
        seed_raw = data.get('fracture_seed')
        try:
            fracture_seed = int(seed_raw) if seed_raw is not None and str(seed_raw) != '' else None
        except (TypeError, ValueError):
            fracture_seed = None
        if mode in ('simulation', 'sim'):
            ok, info = self.begin_simulation_session(
                trial_id, max_iterations, random_fracture=random_fracture,
                fracture_seed=fracture_seed)
        elif mode in ('demo', 'vision', 'demo_vision'):
            ok, info = self.begin_demo_session(trial_id, max_iterations)
        else:
            self.session_mode = mode
            ok, info = self.begin_session(trial_id, max_iterations)
        self.get_logger().info(f'Start ROS ({mode}) -> {info} ({ok})')

    def on_acquisition_start(self, msg):
        """La camera du digital twin vient de demarrer (bouton Focus ecran)."""
        self.camera_on = True
        self.get_logger().info('Camera du twin demarree')
        # Ne pas emettre d'evenement d'acquisition pour une session deja terminee.
        if self.session_id and not self.session_completed:
            self.send_acquisition_started()

    def on_acquisition_stop(self, msg):
        """La camera du twin vient d'etre fermee (vue d'ensemble, reset, changement de mode)."""
        self.camera_on = False
        self.get_logger().info('Camera du twin arretee')

    def begin_session(self, trial_id, max_iterations):
        """WF1 puis goal d'alignement ; le START part quand le noeud attend."""
        self.session_id = trial_id
        self.local_session_fallback = False
        self.wf1_started = False
        self.acquisition_started = False
        self.session_completed = False
        self.frame_count = 0
        self.frames_received = 0
        self.await_wait_start = True
        session_id = self.send_wf1_session_started()
        if self.camera_on:
            # camera deja allumee avant le clic Start : l'acquisition commence.
            self.send_acquisition_started()
        return self.send_align_goal(session_id, max_iterations)

    # ---------- modes simulation / démo ----------
    def _default_sim_script(self):
        candidates = []
        env_root = os.environ.get('ORTHOALIGN_P09_ROOT')
        if env_root:
            candidates.append(Path(env_root) / 'tools' / 'sim_plan.py')
        try:
            here = Path(__file__).resolve()
            candidates.extend([
                here.parents[3] / 'orthoalign_p09' / 'tools' / 'sim_plan.py',
                Path.cwd() / 'orthoalign_p09' / 'tools' / 'sim_plan.py',
            ])
        except Exception:
            pass
        candidates.append(Path('/home/sa3d/ORTHOALIGN-AI/orthoalign_p09/tools/sim_plan.py'))
        for candidate in candidates:
            try:
                if candidate.is_file():
                    return candidate
            except OSError:
                continue
        return candidates[0]

    def get_sim_plan(self, force=False, random_fracture=False, seed=None):
        """Charge (et met en cache) le plan de simulation calculé par les fonctions de Mounir.

        ``random_fracture=True`` relance le générateur avec une fracture aléatoire
        (graine éventuellement fournie) et ne réutilise pas le plan en cache.
        """
        if self._sim_plan is not None and not force and not random_fracture:
            return self._sim_plan
        if not self.sim_script.is_file():
            raise FileNotFoundError(f'script de simulation introuvable : {self.sim_script}')
        cmd = [sys.executable, str(self.sim_script), '--compact']
        if random_fracture:
            cmd.append('--random')
            if seed is not None:
                cmd.extend(['--seed', str(seed)])
        proc = subprocess.run(
            cmd,
            capture_output=True, text=True, timeout=60,
        )
        if proc.returncode != 0:
            raise RuntimeError((proc.stderr or proc.stdout or 'échec du générateur').strip()[:800])
        data = json.loads(proc.stdout)
        if data.get('kind') != 'orthoalign_simulation_plan':
            raise RuntimeError('format de plan de simulation inattendu')
        self._sim_plan = data
        return data

    def get_real_measurement(self, run_dir=None):
        """Lit un run réel (ou SYN de test) et retourne le contrat du pont.

        Lecture seule : aucune session, aucun webhook, aucune exécution n'est
        déclenchée. Le run par défaut est le dernier sous ``real_runs_root``.
        """
        resolved = measurement_bridge.resolve_run_dir(run_dir, self.real_runs_root)
        return measurement_bridge.evaluate_run(resolved)

    def _reset_session_flags(self, trial_id):
        self.session_id = trial_id
        self.local_session_fallback = False
        self.wf1_started = False
        self.acquisition_started = False
        self.session_completed = False
        self.frame_count = 0
        self.frames_received = 0
        self.await_wait_start = False
        self._wf2_plan_sent = False

    def _begin_wf1_async(self):
        """Publie le début de session et envoie WF1 sans bloquer le démarrage virtuel."""
        payload = {
            "event_type": "SESSION_STARTED",
            "source": "start_button",
            "timestamp": now_iso(),
            "device_id": "ESP32-001",
        }
        local = dict(payload)
        local['session_id'] = self.session_id
        local['session_status'] = 'INITIALIZED'
        local['local_fallback'] = True
        self.wf1_started = True
        self.local_session_fallback = True
        self._wf1_start_seq += 1
        start_seq = self._wf1_start_seq
        self.pub_wf_session.publish(String(data=json.dumps(local)))
        self.get_logger().info('WF1 -> SESSION_STARTED (async)')

        def post():
            # F-Automation peut renvoyer 404 le temps que le webhook devienne
            # disponible. Le SESSION_STARTED etant unique, on le retente pour
            # ne pas perdre le debut de session cote workflow.
            max_attempts = 30
            for attempt in range(1, max_attempts + 1):
                if self._wf1_start_seq != start_seq or self.session_completed:
                    return
                reply = self.post_webhook_sync(self.wf1_url, payload, quiet=(attempt > 1))
                if reply:
                    if self._wf1_start_seq != start_seq:
                        return
                    if reply.get('session_id') and self.local_session_fallback:
                        self.session_id = str(reply['session_id'])
                        self.local_session_fallback = False
                        self.get_logger().info(f'WF1 <- session_id {self.session_id}')
                    if attempt > 1:
                        self.get_logger().info(
                            f'WF1 SESSION_STARTED delivre apres {attempt} tentatives')
                    self.on_webhook_response('reply:SESSION_STARTED', reply)
                    return
                if attempt == 1:
                    self.get_logger().warn(
                        'WF1 SESSION_STARTED non delivre, nouvelles tentatives...')
                if attempt < max_attempts:
                    time.sleep(2.0)
            self.get_logger().error(
                'WF1 SESSION_STARTED non delivre apres 30 tentatives')

        threading.Thread(target=post, daemon=True).start()

    def _publish_sim(self, payload):
        self.pub_simulation.publish(String(data=json.dumps(payload, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))))

    def begin_simulation_session(self, trial_id, max_iterations, random_fracture=False,
                                 fracture_seed=None):
        self.session_mode = 'simulation'
        self._reset_session_flags(trial_id)
        self._sim_token += 1
        self._sim_executing = False
        self._sim_state = 'planning'
        self._begin_wf1_async()
        try:
            plan = self.get_sim_plan(force=True, random_fracture=random_fracture,
                                     seed=fracture_seed)
        except Exception as exc:  # noqa: BLE001
            self._sim_state = 'error'
            self.get_logger().error(f'Plan de simulation indisponible : {exc}')
            self._publish_sim({'type': 'error', 'state': 'IDLE',
                               'message': f'Plan de simulation indisponible : {exc}'})
            return False, f'Plan de simulation indisponible : {exc}'
        self._plan_seq += 1
        if plan.get('random_fracture'):
            self.plan_id = f'PLAN-RAND-{self._plan_seq:03d}'
            # La fracture aléatoire expose les poses absolues de la plateforme :
            # le twin les affiche telles quelles et la décision humaine porte
            # sur ce plan précis.
            self.current_pose = dict(plan.get('current_position') or {})
            self.target_pose = dict(plan.get('target_position') or {})
        else:
            self.plan_id = f'PLAN-SIM-{self._plan_seq:03d}'
            # Le workflow travaille en déplacement relatif à la position home.
            self.current_pose = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
            offset = plan.get('platform_target_offset_mm', {})
            move = plan.get('proposed_movement', {})
            self.target_pose = {
                'x': float(offset.get('x_mm', move.get('delta_x', 0.0))),
                'y': float(offset.get('y_mm', move.get('delta_y', 0.0))),
                'z': float(offset.get('z_mm', move.get('delta_z', 0.0))),
                'roll': float(move.get('delta_roll', 0.0)),
                'pitch': float(move.get('delta_pitch', 0.0)),
                'yaw': float(move.get('delta_yaw', 0.0)),
            }
        self._sim_state = 'waiting'
        self._publish_sim({
            'type': 'plan', 'session_id': self.session_id, 'plan_id': self.plan_id,
            'state': 'WAIT_DECISION', 'status': 'PLAN_PENDING',
            'mode': 'simulation', 'random_fracture': bool(plan.get('random_fracture')),
            'plan': plan,
        })
        # Le workflow WF1 peut adopter un session_id par callback juste après
        # le Start. On laisse une courte fenêtre avant WF2, sans bloquer le twin.
        threading.Thread(target=self._send_wf2_plan_when_ready,
                         args=(self.session_id,), daemon=True).start()
        return True, ('Fracture aléatoire générée · plan en attente de validation'
                      if plan.get('random_fracture') else 'Plan de simulation en attente de validation')

    def _send_wf2_plan_when_ready(self, initial_session_id):
        for _ in range(30):
            if self.session_completed:
                return
            if self.session_id != initial_session_id or not self.local_session_fallback:
                time.sleep(0.1)
                break
            time.sleep(0.1)
        if self.session_completed:
            return
        self.send_wf2_plan()

    def begin_demo_session(self, trial_id, max_iterations):
        self.session_mode = 'demo'
        self._reset_session_flags(trial_id)
        self._sim_token += 1
        self._sim_executing = False
        self._sim_state = 'vision'
        self._begin_wf1_async()
        if self.camera_on:
            self.send_acquisition_started()
        self._publish_sim({'type': 'demo', 'mode': 'demo', 'session_id': self.session_id,
                           'state': 'VISION', 'status': 'DEMO_VISION'})
        return True, 'Session démo vision démarrée'

    # ---------- WF1 : acquisition (entrees) ----------
    def on_acquisition_frames(self, msg):
        """Le digital twin compte les images recues (Flask /frame -> ROS)."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self.frames_received = int(data.get('frames_received', self.frames_received))
        self.fps = float(data.get('fps', self.fps))
        self.last_frame_ts = time.monotonic()
        self.last_frame_timestamp = data.get('last_frame_timestamp') or now_iso()
        self.frame_count = max(self.frame_count, self.frames_received)
        self.pub_wf_frames.publish(String(data=str(self.frames_received)))

    def send_acquisition_updated(self):
        payload = {
            "event_type": "ACQUISITION_UPDATED",
            "session_id": self.session_id,
            "stream_id": "VIDEO-001",
            "device_id": "CAM-001",
            "source": "camera_node",
            "stream_status": "ACTIVE",
            "frames_received": int(self.frames_received),
            "fps": round(float(self.fps), 1),
            "last_frame_timestamp": self.last_frame_timestamp or now_iso(),
            "timestamp": now_iso(),
        }
        self.get_logger().info(f'WF1 -> ACQUISITION_UPDATED ({self.frames_received} img)')
        self.send_webhook(self.wf1_url, payload)

    def send_stream_error(self):
        payload = {
            "event_type": "ACQUISITION_ERROR",
            "session_id": self.session_id,
            "stream_id": "VIDEO-001",
            "source": "camera_node",
            "device_id": "CAM-001",
            "error_type": "STREAM_INTERRUPTED",
            "stream_status": "ERROR",
            "last_frame_timestamp": self.last_frame_timestamp or now_iso(),
            "timestamp": now_iso(),
            "message": "Video stream interrupted",
        }
        self.get_logger().warn('WF1 -> ACQUISITION_ERROR (flux interrompu)')
        self.send_webhook(self.wf1_url, payload)

    def send_stream_resumed(self):
        payload = {
            "event_type": "ACQUISITION_RESUMED",
            "error_id": self.stream_error_id,
            "session_id": self.session_id,
            "stream_id": "VIDEO-001",
            "source": "camera_node",
            "device_id": "CAM-001",
            "stream_status": "ACTIVE",
            "timestamp": now_iso(),
            "frames_received": int(self.frames_received),
            "message": "Video stream resumed",
        }
        self.get_logger().info('WF1 -> ACQUISITION_RESUMED')
        self.send_webhook(self.wf1_url, payload)

    def on_tick(self):
        """Une horloge pour ACQUISITION_UPDATED et la surveillance du flux."""
        if not self.session_id or not self.acquisition_started or self.session_completed:
            return
        now = time.monotonic()
        reference = self.last_frame_ts if self.last_frame_ts is not None else self.acquisition_started_at
        fresh = (now - reference) <= self.stream_timeout_s

        if self.stream_error:
            if fresh:
                self.stream_error = False
                self.send_stream_resumed()
        elif not fresh:
            self.stream_error = True
            self.stream_error_id = f"ERR-{self.session_id}-{int(time.time() * 1000)}"
            self.send_stream_error()

        if fresh and (now - self.last_acq_update) >= self.acquisition_update_s:
            self.last_acq_update = now
            self.send_acquisition_updated()

    def cancel_active_goal(self):
        """Annule le goal d'alignement en cours (evite un goal bloque en WAIT_START)."""
        handle = self.active_goal_handle
        if handle is None:
            return
        try:
            handle.cancel_goal_async()
            self.get_logger().info('Annulation du goal alignement demandee')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Annulation du goal impossible : {exc}')

    def on_button(self, msg):
        """Bouton Stop : la session se termine (WF1 SESSION_COMPLETED)."""
        if msg.data == 'STOP':
            self.cancel_active_goal()
        if msg.data == 'STOP' and self.session_mode == 'simulation':
            self._sim_token += 1
            self._sim_executing = False
            self._sim_state = 'idle'
            self._publish_sim({'type': 'stopped', 'session_id': self.session_id, 'state': 'IDLE'})
        if msg.data == 'STOP' and self.session_mode == 'demo':
            self._publish_sim({'type': 'demo_stopped', 'session_id': self.session_id, 'state': 'IDLE'})
        if msg.data == 'STOP' and self.session_id and not self.session_completed:
            self.session_completed = True
            self.acquisition_started = False
            payload = {
                "event_type": "SESSION_COMPLETED",
                "session_id": self.session_id,
                "stream_id": "VIDEO-001",
                "source": "physical_button",
                "device_id": "ESP32-001",
                "stream_status": "STOPPED",
                "total_frames_received": int(self.frames_received),
                "end_timestamp": now_iso(),
                "completion_status": "SUCCESS",
                "timestamp": now_iso(),
            }
            self.get_logger().info('WF1 -> SESSION_COMPLETED')
            threading.Thread(target=self.send_wf1_event,
                             args=(payload, 'SESSION_COMPLETED'), daemon=True).start()

    def on_decision_request(self, msg):
        """Decision humaine cliquee dans le twin : transmise par ROS."""
        data = msg.data.strip()
        try:
            parsed = json.loads(data)
            if isinstance(parsed, dict):
                data = parsed.get('decision', data)
        except ValueError:
            pass
        self.get_logger().info(f'Decision ROS : {data}')
        if self.session_mode == 'simulation':
            self.handle_simulation_decision(data)
            return
        if self.session_mode == 'demo':
            self.get_logger().info('Décision ignorée en mode démo vision')
            return
        self.send_decision(data)

    def _human_decision_payload(self, decision_en, comment=None):
        comments = {"VALIDATE": "Correction plan approved",
                    "REJECT": "Correction plan rejected",
                    "CANCEL": "Correction cancelled by operator"}
        return {
            "event": "HUMAN_DECISION",
            "session_id": self.session_id,
            "plan_id": self.plan_id,
            "decision": decision_en,
            "operator_id": "OP-01",
            "timestamp": now_iso(),
            "comment": comment or comments.get(decision_en, f"Decision {decision_en}"),
        }

    def _send_human_decision(self, decision_en):
        self.get_logger().info(f'WF2 -> HUMAN_DECISION {decision_en}')
        self.send_webhook(self.wf2_twin_url, self._human_decision_payload(decision_en))

    def handle_simulation_decision(self, decision_str):
        key = decision_str.strip().upper()
        map_in = {"VALIDER": "VALIDATE", "REJETER": "REJECT", "ANNULER": "CANCEL",
                  "VALIDATE": "VALIDATE", "REJECT": "REJECT", "CANCEL": "CANCEL"}
        decision_en = map_in.get(key)
        if not decision_en:
            self.get_logger().warn(f'Décision de simulation inconnue : {decision_str}')
            return
        if not self._wf2_plan_sent:
            self.send_wf2_plan()
        self._send_human_decision(decision_en)
        if decision_en == 'VALIDATE':
            if self._sim_executing or self._sim_state in ('executing', 'done'):
                self.get_logger().warn('Validation ignorée : simulation déjà exécutée')
                return
            if not self._sim_plan:
                self.get_logger().error('Aucun plan de simulation à exécuter')
                return
            self._sim_executing = True
            self._sim_state = 'executing'
            self._sim_token += 1
            token = self._sim_token
            self._publish_sim({
                'type': 'execute', 'session_id': self.session_id, 'plan_id': self.plan_id,
                'state': 'EXECUTING', 'status': 'EXECUTING', 'mode': 'simulation',
                'steps': self._sim_plan.get('steps', []),
            })
            threading.Thread(target=self._run_sim_sequence,
                             args=(self._sim_plan, token), daemon=True).start()
        else:
            self._sim_state = 'idle'
            self._publish_sim({'type': 'decision', 'decision': decision_en,
                               'session_id': self.session_id, 'plan_id': self.plan_id,
                               'state': 'IDLE'})

    def _send_sim_wf3(self, cycle_id, actual_pose):
        wf3_payload = {
            "event": "FINAL_MEASUREMENTS",
            "session_id": self.session_id,
            "plan_id": self.plan_id,
            "cycle_id": cycle_id,
            "timestamp": now_iso(),
            "coordinate_frame": "world",
            "position_unit": "mm",
            "angle_unit": "deg",
            "actual_position": dict(actual_pose),
        }
        if self.session_mode == 'simulation' and self._sim_plan:
            wf3_payload.update({
                'mode': 'simulation',
                'carriage_x_mm': self._sim_plan.get('carriage_x_mm'),
                'gap_initial_mm': self._sim_plan.get('initial_gap_mm'),
                'gap_target_mm': self._sim_plan.get('final_gap_mm'),
            })
            if self._sim_plan.get('random_fracture'):
                wf3_payload.update({
                    'random_fracture': True,
                    'fracture_seed': self._sim_plan.get('fracture_seed'),
                    'initial_gap_mm': self._sim_plan.get('initial_gap_mm'),
                    'carriage_initial_x_mm': self._sim_plan.get('carriage_initial_x_mm'),
                    'carriage_x_mm': self._sim_plan.get('carriage_x_mm'),
                })
        self.send_webhook(self.wf3_url, wf3_payload)

    def _send_sim_wf4(self, plan):
        wf4_payload = {
            "event": "FINAL_CORRECTION_COMPLETED",
            "session_id": self.session_id,
            "plan_id": self.plan_id,
            "cycle_id": len(plan.get('steps', [])),
            "timestamp": now_iso(),
            "coordinate_frame": "world",
            "position_unit": "mm",
            "angle_unit": "deg",
            "target_position": self.target_pose,
            "commanded_movement": dict(plan.get('proposed_movement', {})),
            "actual_position": self.target_pose,
            "execution_status": "COMPLETED",
        }
        if self.session_mode == 'simulation':
            wf4_payload.update({
                'mode': 'simulation',
                'carriage_x_mm': plan.get('carriage_x_mm'),
                'gap_initial_mm': plan.get('initial_gap_mm'),
                'gap_target_mm': plan.get('final_gap_mm'),
            })
            if plan.get('random_fracture'):
                wf4_payload.update({
                    'random_fracture': True,
                    'fracture_seed': plan.get('fracture_seed'),
                    'initial_gap_mm': plan.get('initial_gap_mm'),
                    'carriage_initial_x_mm': plan.get('carriage_initial_x_mm'),
                })
        self.send_webhook(self.wf4_url, wf4_payload)

    def _run_sim_sequence(self, plan, token):
        try:
            steps = plan.get('steps', [])
            for index, step in enumerate(steps):
                time.sleep(max(0.1, float(step.get('duration_s', 1.5))))
                if token != self._sim_token or self.session_completed:
                    return
                actual = self.target_pose if step.get('action') == 'P11' else self.current_pose
                self._send_sim_wf3(index + 1, actual)
            if token != self._sim_token or self.session_completed:
                return
            self._send_sim_wf4(plan)
            self._sim_state = 'done'
            self._sim_executing = False
            self._publish_sim({'type': 'done', 'session_id': self.session_id, 'plan_id': self.plan_id,
                               'state': 'ALIGNED', 'status': 'ALIGNED', 'mode': 'simulation'})
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Séquence de simulation en échec : {exc}')
            self._sim_state = 'error'
            self._sim_executing = False
            self._publish_sim({'type': 'error', 'state': 'IDLE', 'message': str(exc)})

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
        self.acquisition_started_at = time.monotonic()
        self.frames_received = 0
        self.fps = 0.0
        self.last_frame_ts = None
        self.last_frame_timestamp = None
        self.stream_error = False
        self.stream_error_id = None
        self.last_acq_update = time.monotonic()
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
            self.local_session_fallback = False
            self.on_webhook_response('reply:SESSION_STARTED', reply)
            self.pub_wf_session.publish(String(data=json.dumps(reply)))
            self.get_logger().info(f'WF1 <- session_id {self.session_id}')
        else:
            if not self.session_id:
                self.session_id = 'ORTHO-' + now_iso()[:19].replace('-', '').replace(':', '').replace('T', '-')
            self.local_session_fallback = True
            local = dict(payload)
            local['session_id'] = self.session_id
            local['session_status'] = 'INITIALIZED'
            local['local_fallback'] = True
            self.pub_wf_session.publish(String(data=json.dumps(local)))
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
        if not self.acquisition_started:
            self.send_acquisition_started()
        self.frame_count += 1
        self.frames_received += 1
        now = time.monotonic()
        if self._last_image_time is not None:
            dt = now - self._last_image_time
            if dt > 0:
                inst = 1.0 / dt
                self.fps = inst if self.fps == 0 else 0.8 * self.fps + 0.2 * inst
        self._last_image_time = now
        self.last_frame_ts = now
        self.last_frame_timestamp = now_iso()
        if self.frame_count % 10 == 0:
            self.pub_wf_frames.publish(String(data=str(self.frame_count)))

    def on_perception_error(self, msg):
        # ACQUISITION_ERROR / RESUMED sont pilotes par la surveillance du flux
        # (on_tick) : une mesure invalide n'est pas une coupure de flux.
        self.had_error = not msg.valid

    def on_pose_state(self, msg):
        self.current_pose = {
            "x": msg.surge * 1000, "y": msg.sway * 1000, "z": msg.heave * 1000,
            "roll": msg.roll * 57.2958, "pitch": msg.pitch * 57.2958, "yaw": msg.yaw * 57.2958
        }

    def on_plan(self, msg):
        """Recoit le plan de correction (cible + pas) du noeud d'alignement."""
        p = msg.target
        self.target_pose = {
            "x": p.surge * 1000.0, "y": p.sway * 1000.0, "z": p.heave * 1000.0,
            "roll": p.roll * 57.2958, "pitch": p.pitch * 57.2958, "yaw": p.yaw * 57.2958,
        }
        self.get_logger().info(
            'Plan recu -> cible x=%.2f mm y=%.2f mm z=%.2f mm '
            'roll=%.2f deg pitch=%.2f deg yaw=%.2f deg (%d pas)'
            % (self.target_pose['x'], self.target_pose['y'], self.target_pose['z'],
               self.target_pose['roll'], self.target_pose['pitch'], self.target_pose['yaw'],
               len(msg.steps))
        )

    def on_state_change(self, msg):
        state = msg.data
        if self.session_mode in ('simulation', 'demo'):
            # Le plan et la trajectoire sont pilotés par le mode virtuel.
            return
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
            self.send_wf2_plan()

    def send_wf2_plan(self):
        if not self.session_id or self._wf2_plan_sent:
            return
        self._wf2_plan_sent = True
        wf2_payload = {
            "session_id": self.session_id,
            "plan_id": self.plan_id,
            "timestamp": now_iso(),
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
        if self.session_mode == 'simulation' and self._sim_plan:
            plan = self._sim_plan
            wf2_payload.update({
                'mode': 'simulation',
                'carriage_x_mm': plan.get('carriage_x_mm'),
                'gap_initial_mm': plan.get('initial_gap_mm'),
                'gap_target_mm': plan.get('final_gap_mm'),
            })
            if plan.get('random_fracture'):
                wf2_payload.update({
                    'random_fracture': True,
                    'fracture_seed': plan.get('fracture_seed'),
                    'carriage_initial_x_mm': plan.get('carriage_initial_x_mm'),
                    'current_position': plan.get('current_position'),
                    'target_position': plan.get('target_position'),
                    'proposed_movement': plan.get('proposed_movement'),
                    'servo_horn_delta_deg': plan.get('servo_horn_delta_deg'),
                })
        self.get_logger().info('WF2 -> Human Validation (plan PENDING)')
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
            self.get_logger().warn('Goal alignement refuse')
            return
        self.active_goal_handle = goal_handle
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.active_goal_handle = None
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
        self.current_pose = {
            "x": fb.actual_position.surge * 1000, "y": fb.actual_position.sway * 1000, "z": fb.actual_position.heave * 1000,
            "roll": fb.actual_position.roll * 57.2958, "pitch": fb.actual_position.pitch * 57.2958, "yaw": fb.actual_position.yaw * 57.2958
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
        key = decision_str.strip().upper()
        ros_map = {"VALIDER": "VALIDER", "REJETER": "REJETER", "ANNULER": "ANNULER",
                   "VALIDATE": "VALIDER", "REJECT": "REJETER", "CANCEL": "ANNULER"}
        out_map = {"VALIDER": "VALIDATE", "REJETER": "REJECT", "ANNULER": "CANCEL",
                   "VALIDATE": "VALIDATE", "REJECT": "REJECT", "CANCEL": "CANCEL"}
        comments = {"VALIDATE": "Correction plan approved",
                    "REJECT": "Correction plan rejected",
                    "CANCEL": "Correction cancelled by operator"}
        ros_decision = ros_map.get(key, "REJETER")
        decision_en = out_map.get(key, key)

        service_ok = False
        if self.decision_client.wait_for_service(timeout_sec=2.0):
            req = Decision.Request()
            req.decision = ros_decision
            self.decision_client.call_async(req)
            service_ok = True

        # WF2 entrant : "Human Decision" depuis le digital twin.
        wf2_decision = {
            "event": "HUMAN_DECISION",
            "session_id": self.session_id,
            "plan_id": self.plan_id,
            "decision": decision_en,
            "operator_id": "OP-01",
            "timestamp": now_iso(),
            "comment": comments.get(decision_en, f"Decision {decision_en}")
        }
        self.get_logger().info(f'WF2 -> HUMAN_DECISION {decision_en}')
        self.send_webhook(self.wf2_twin_url, wf2_decision)
        return service_ok, "Décision envoyée"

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
    mode = (req.mode or 'simulation').strip().lower()
    if mode in ('simulation', 'sim'):
        success, msg = node.begin_simulation_session(
            req.trial_id, req.max_iterations, random_fracture=req.random_fracture,
            fracture_seed=req.fracture_seed)
    elif mode in ('demo', 'vision', 'demo_vision'):
        success, msg = node.begin_demo_session(req.trial_id, req.max_iterations)
    else:
        node.session_mode = mode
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

@app.get("/api/real/measurement")
def real_measurement(run_dir: str | None = None):
    """Aperçu en lecture seule d'un run de mesure réel via le pont.

    Ne démarre aucune session et n'envoie aucun webhook. Utile pour vérifier
    le mapping des valeurs avant de brancher le mode réel du twin.
    """
    if node is None:
        return {"ok": False, "error": "gateway not ready"}
    try:
        measurement = node.get_real_measurement(run_dir)
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": str(exc)}
    return {"ok": True, "measurement": measurement}

@app.get("/api/simulation_plan")
def simulation_plan():
    """Plan virtuel courant (mêmes calculs que Mounir, scénario de simulation)."""
    try:
        return node.get_sim_plan() if node else {"error": "gateway not ready"}
    except Exception as exc:  # noqa: BLE001
        return {"error": str(exc)}

@app.get("/api/status")
def status():
    return {"status": "running", "session_id": node.session_id if node else None}

def main():
    uvicorn.run(app, host="0.0.0.0", port=8000)