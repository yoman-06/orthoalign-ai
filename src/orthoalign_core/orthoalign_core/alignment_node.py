"""alignment_node: state machine + action server /ortho/align. F-04, F-05.

Flow (trial = one action goal):
  WAIT_START --START--> PLANNING -> CHECKING (digital twin) -> WAIT_DECISION (WF2)
  --VALIDER--> EXECUTING (closed loop) -> ALIGNED | REJECTED | INCIDENT
  STOP  : motors stopped (confirmed), state STOPPED, START resumes with a new plan
  RESET : motors homed, trial cancelled
"""
import importlib
import queue
import time
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from orthoalign_interfaces.action import Align
from orthoalign_interfaces.msg import OrthoError, Pose6D, Plan6D
from orthoalign_interfaces.srv import CheckPlan, Decision
from .qos import RELIABLE_QOS
from . import planning as pl
from . import hardcoded_plan as hp


def arr_to_pose(a, stamp):
    m = Pose6D()
    m.header.stamp = stamp
    m.surge, m.sway, m.heave, m.roll, m.pitch, m.yaw = [float(x) for x in a]
    return m


def pose_to_arr(m):
    return np.array([m.surge, m.sway, m.heave, m.roll, m.pitch, m.yaw])


def err_to_arr(e):
    return np.array([e.surge_px, e.sway_px, e.heave_px, e.roll_rad, e.pitch_rad, e.yaw_rad])


class AlignmentNode(Node):
    def __init__(self):
        super().__init__('alignment_node')
        P = self.declare_parameter
        P('tolerance_px', 5.0)
        P('tolerance_deg', 3.0)
        P('calib_scale', [0.001, 0.001, 0.001, 1.0, 1.0, 1.0])  # image error -> physical (sign + unit)
        P('kp', 0.5)
        P('step_max_trans_m', 0.002)
        P('step_max_rot_rad', 0.05)
        P('limit_trans_m', 0.02)
        P('limit_rot_rad', 0.2)
        P('obs_max_age_s', 1.0)
        P('settle_time_s', 0.5)
        P('decision_timeout_s', 300.0)
        P('require_sim_check', False)   # set true once the digital twin serves /sim/check_plan
        P('use_hardcoded_plan', True)   # true : utilise hardcoded_plan.py (pas de calcul image)
        P('service_timeout_s', 3.0)

        g = self.get_parameter
        self.scale = np.array(g('calib_scale').value, float)
        self.kp = g('kp').value
        self.step_max = np.array([g('step_max_trans_m').value] * 3 + [g('step_max_rot_rad').value] * 3)
        self.limits = np.array([g('limit_trans_m').value] * 3 + [g('limit_rot_rad').value] * 3)
        self.tol_px = g('tolerance_px').value
        self.tol_rad = np.deg2rad(g('tolerance_deg').value)
        self.use_hardcoded_plan = bool(g('use_hardcoded_plan').value)

        self.err = None
        self.err_t = 0.0
        self.pose = None
        self.btn_q = queue.Queue()
        self.dec_q = queue.Queue()
        self.state = 'IDLE'
        self.busy = False

        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cmd = self.create_publisher(Pose6D, '/ortho/pose_command', RELIABLE_QOS)
        self.pub_plan = self.create_publisher(Plan6D, '/ortho/plan', RELIABLE_QOS)
        self.pub_state = self.create_publisher(String, '/ortho/state', latched)
        self.create_subscription(OrthoError, '/ortho/error', self.on_error, RELIABLE_QOS, callback_group=cb)
        self.create_subscription(Pose6D, '/ortho/pose_state', self.on_pose, RELIABLE_QOS, callback_group=cb)
        self.create_subscription(String, '/ortho/button', lambda m: self.btn_q.put(m.data),
                                 RELIABLE_QOS, callback_group=cb)
        self.cli_check = self.create_client(CheckPlan, '/sim/check_plan', callback_group=cb)
        self.cli_stop = self.create_client(Trigger, '/esp32/stop', callback_group=cb)
        self.cli_home = self.create_client(Trigger, '/esp32/home', callback_group=cb)
        self.create_service(Decision, '/ortho/decision', self.on_decision, callback_group=cb)
        self.server = ActionServer(self, Align, '/ortho/align', execute_callback=self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda gh: CancelResponse.ACCEPT,
                                   callback_group=cb)
        self.set_state('IDLE')

    # ---------- inputs
    def on_error(self, m):
        self.err, self.err_t = m, time.monotonic()

    def on_pose(self, m):
        self.pose = pose_to_arr(m)

    def on_decision(self, req, res):
        d = req.decision.strip().upper()
        if self.state != 'WAIT_DECISION' or d not in ('VALIDER', 'REJETER', 'ANNULER'):
            res.accepted, res.message = False, f'decision {d} not expected in state {self.state}'
        else:
            self.dec_q.put(d)
            res.accepted, res.message = True, 'ok'
        return res

    def on_goal(self, goal):
        if self.busy:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    # ---------- helpers
    def set_state(self, s):
        self.state = s
        self.pub_state.publish(String(data=s))
        self.get_logger().info(f'state -> {s}')

    def call(self, client, req):
        if not client.wait_for_service(timeout_sec=1.0):
            return None
        fut = client.call_async(req)
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > self.get_parameter('service_timeout_s').value:
                return None
            time.sleep(0.02)
        return fut.result()

    def hw(self, client):
        r = self.call(client, Trigger.Request())
        return bool(r and r.success)

    def fresh_error(self):
        """(error, reason). Reason is non-empty when motion must be blocked."""
        if self.err is None or time.monotonic() - self.err_t > self.get_parameter('obs_max_age_s').value:
            return None, 'image missing or stale'
        if not self.err.valid:
            return None, self.err.reason or 'invalid measurement'
        return self.err, ''

    def wait_fresh_error(self, gh, timeout=2.0):
        t0 = time.monotonic()
        while True:
            e, reason = self.fresh_error()
            if e is not None:
                return e, '', None
            k = self.poll_interrupt(gh)
            if k or time.monotonic() - t0 > timeout:
                return None, reason, k
            time.sleep(0.05)

    def poll_interrupt(self, gh):
        if gh.is_cancel_requested:
            return 'CANCEL'
        while True:
            try:
                ev = self.btn_q.get_nowait()
            except queue.Empty:
                return None
            if ev in ('STOP', 'RESET'):
                return ev

    def sleep_poll(self, gh, secs):
        t0 = time.monotonic()
        while time.monotonic() - t0 < secs:
            k = self.poll_interrupt(gh)
            if k:
                return k
            time.sleep(0.05)
        return None

    def on_interrupt(self, kind):
        """Apply an interruption; returns the outcome string or 'STOPPED'."""
        self.hw(self.cli_stop)           # confirmed stop (ACK from the ESP32)
        if kind == 'STOP':
            self.set_state('STOPPED')
            return 'STOPPED'
        if kind == 'RESET':
            self.hw(self.cli_home)
        return 'CANCELLED'

    def drain(self, q):
        while not q.empty():
            q.get_nowait()

    # ---------- trial
    def execute(self, gh):
        self.busy = True
        trial_id, max_it = gh.request.trial_id, gh.request.max_iterations or 10
        self.drain(self.btn_q)
        self.drain(self.dec_q)
        self.initial = None
        self.reason = ''
        outcome = 'CANCELLED'
        try:
            while True:
                self.set_state('WAIT_START')
                ev = self.wait_start(gh)
                if ev != 'START':
                    outcome = self.on_interrupt(ev) if ev == 'CANCEL' else 'CANCELLED'
                    if ev == 'RESET':
                        self.hw(self.cli_home)
                    break
                outcome = self.run(gh, trial_id, max_it)
                if outcome != 'STOPPED':
                    break
                self.drain(self.btn_q)   # STOPPED: wait for START again
        except Exception as ex:  # any bug must not leave the mechanism moving
            self.get_logger().error(f'incident: {ex}')
            self.hw(self.cli_stop)
            outcome, self.reason = 'INCIDENT', str(ex)
        return self.finish(gh, outcome)

    def wait_start(self, gh):
        while True:
            if gh.is_cancel_requested:
                return 'CANCEL'
            try:
                ev = self.btn_q.get(timeout=0.1)
            except queue.Empty:
                continue
            if ev in ('START', 'RESET'):
                return ev

    def run(self, gh, trial_id, max_it):
        if self.use_hardcoded_plan:
            return self.run_hardcoded(gh, trial_id, max_it)
        # --- PLANNING
        self.set_state('PLANNING')
        e, reason, k = self.wait_fresh_error(gh)
        if k:
            return self.on_interrupt(k)
        if e is None:
            self.reason = reason
            return 'REJECTED'
        if self.initial is None:
            self.initial = e
        pose0 = self.pose if self.pose is not None else np.zeros(6)
        if self.pose is None:
            self.get_logger().warn('no /ortho/pose_state: starting from zero pose')
        steps, target, why = pl.compute_plan(pose0, err_to_arr(e), self.scale, self.kp,
                                             self.step_max, self.limits)
        if steps is None:
            self.reason = why
            return 'REJECTED'
        now = self.get_clock().now().to_msg()
        plan = Plan6D()
        plan.header.stamp, plan.trial_id = now, trial_id
        plan.target = arr_to_pose(target, now)
        plan.steps = [arr_to_pose(s, now) for s in steps]
        self.pub_plan.publish(plan)

        # --- CHECKING in the digital twin
        self.set_state('CHECKING')
        r = self.call(self.cli_check, CheckPlan.Request(plan=plan))
        if r is None:
            if self.get_parameter('require_sim_check').value:
                self.reason = 'digital twin unavailable'
                return 'REJECTED'
            self.get_logger().warn('digital twin check skipped (service unavailable)')
        elif not r.ok:
            self.reason = f'twin check failed: {r.message}'
            return 'REJECTED'

        # --- WAIT_DECISION (WF2)
        self.set_state('WAIT_DECISION')
        t0 = time.monotonic()
        while True:
            k = self.poll_interrupt(gh)
            if k:
                return self.on_interrupt(k)
            try:
                d = self.dec_q.get(timeout=0.1)
                break
            except queue.Empty:
                if time.monotonic() - t0 > self.get_parameter('decision_timeout_s').value:
                    self.reason = 'decision timeout'
                    return 'REJECTED'
        if d == 'REJETER':
            self.reason = 'rejected by operator'
            return 'REJECTED'
        if d == 'ANNULER':
            self.reason = 'cancelled by operator'
            return 'CANCELLED'

        # --- EXECUTING (closed loop, bounded steps)
        self.set_state('EXECUTING')
        for it in range(1, max_it + 1):
            k = self.poll_interrupt(gh)
            if k:
                return self.on_interrupt(k)
            e, reason, k = self.wait_fresh_error(gh)
            if k:
                return self.on_interrupt(k)
            if e is None:
                self.hw(self.cli_stop)
                self.reason = reason
                return 'INCIDENT'
            self.last = e
            e_img = err_to_arr(e)
            if pl.within_tolerance(e_img, self.tol_px, self.tol_rad):
                return 'ALIGNED'
            pose = self.pose if self.pose is not None else np.zeros(6)
            tgt = pl.target_pose(pose, e_img, self.scale)
            if not pl.check_limits(tgt, self.limits):
                self.hw(self.cli_stop)
                self.reason = 'target out of limits'
                return 'INCIDENT'
            new = pl.next_pose(pose, tgt, self.kp, self.step_max)
            self.pub_cmd.publish(arr_to_pose(new, self.get_clock().now().to_msg()))
            k = self.sleep_poll(gh, self.get_parameter('settle_time_s').value)
            if k:
                return self.on_interrupt(k)
            fb = Align.Feedback()
            fb.cycle_id, fb.iteration, fb.state = it, it, self.state
            stamp = self.get_clock().now().to_msg()
            fb.target_position = arr_to_pose(tgt, stamp)
            fb.commanded_movement = arr_to_pose(new - pose, stamp)
            fb.actual_position = arr_to_pose(self.pose if self.pose is not None else new, stamp)
            fb.execution_status, fb.current_error = 'OK', e
            gh.publish_feedback(fb)
        self.reason = 'residual error after max iterations'
        return 'REJECTED'

    def run_hardcoded(self, gh, trial_id, max_it):
        """Mode démo : envoie directement la cible de hardcoded_plan.py."""
        del max_it
        try:
            importlib.reload(hp)  # permet de modifier hardcoded_plan.py sans redémarrer
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'hardcoded_plan.py invalide, anciennes valeurs gardees : {exc}')
        # --- PLANNING (cible codée en dur, sans mesure image)
        self.set_state('PLANNING')
        current = np.array(self.pose if self.pose is not None else [0.0] * 6, float)
        target = np.array(hp.target_pose_rad_m(), float)
        count = max(1, int(hp.STEP_COUNT))
        steps = [current + (target - current) * (i + 1) / count for i in range(count)]
        steps[-1] = target.copy()

        now = self.get_clock().now().to_msg()
        plan = Plan6D()
        plan.header.stamp, plan.trial_id = now, trial_id
        plan.target = arr_to_pose(target, now)
        plan.steps = [arr_to_pose(step, now) for step in steps]
        self.pub_plan.publish(plan)
        t = hp.TARGET_POSE_MM_DEG
        self.get_logger().info(
            'Plan code en dur : x=%.2f mm y=%.2f mm z=%.2f mm '
            'roll=%.2f deg pitch=%.2f deg yaw=%.2f deg'
            % (t.get('x', 0.0), t.get('y', 0.0), t.get('z', 0.0),
               t.get('roll', 0.0), t.get('pitch', 0.0), t.get('yaw', 0.0))
        )
        # Laisse le gateway recevoir le plan avant WAIT_DECISION.
        time.sleep(0.05)

        # --- CHECKING (même logique que le mode réel ; service optionnel)
        self.set_state('CHECKING')
        r = self.call(self.cli_check, CheckPlan.Request(plan=plan))
        if r is None:
            if self.get_parameter('require_sim_check').value:
                self.reason = 'digital twin unavailable'
                return 'REJECTED'
            self.get_logger().warn('digital twin check skipped (service unavailable)')
        elif not r.ok:
            self.reason = f'twin check failed: {r.message}'
            return 'REJECTED'

        # --- WAIT_DECISION (WF2)
        self.set_state('WAIT_DECISION')
        t0 = time.monotonic()
        while True:
            k = self.poll_interrupt(gh)
            if k:
                return self.on_interrupt(k)
            try:
                d = self.dec_q.get(timeout=0.1)
                break
            except queue.Empty:
                if time.monotonic() - t0 > self.get_parameter('decision_timeout_s').value:
                    self.reason = 'decision timeout'
                    return 'REJECTED'
        if d == 'REJETER':
            self.reason = 'rejected by operator'
            return 'REJECTED'
        if d == 'ANNULER':
            self.reason = 'cancelled by operator'
            return 'CANCELLED'

        # --- EXECUTING : envoi des pas codés en dur
        self.set_state('EXECUTING')
        previous = current.copy()
        for it, pose in enumerate(steps, start=1):
            k = self.poll_interrupt(gh)
            if k:
                return self.on_interrupt(k)
            stamp = self.get_clock().now().to_msg()
            self.pub_cmd.publish(arr_to_pose(pose, stamp))
            k = self.sleep_poll(gh, float(hp.STEP_INTERVAL_S))
            if k:
                return self.on_interrupt(k)

            actual = np.array(self.pose, float) if self.pose is not None else pose
            fb = Align.Feedback()
            fb.cycle_id, fb.iteration, fb.state = it, it, self.state
            fb_stamp = self.get_clock().now().to_msg()
            fb.target_position = arr_to_pose(target, fb_stamp)
            fb.commanded_movement = arr_to_pose(pose - previous, fb_stamp)
            fb.actual_position = arr_to_pose(actual, fb_stamp)
            fb.execution_status = 'OK'
            self.last = self.err
            gh.publish_feedback(fb)
            previous = pose.copy()

        self.reason = 'plan code en dur execute'
        return 'ALIGNED'

    def finish(self, gh, outcome):
        res = Align.Result()
        res.success = outcome == 'ALIGNED'
        res.outcome, res.reason = outcome, self.reason
        res.initial_error = self.initial or OrthoError()
        res.final_error = getattr(self, 'last', None) or self.err or OrthoError()
        self.busy = False
        self.set_state('IDLE')
        if outcome == 'CANCELLED' and gh.is_cancel_requested:
            gh.canceled()
        else:
            gh.succeed()
        self.get_logger().info(f'trial finished: {outcome} {self.reason}')
        return res


def main():
    rclpy.init()
    node = AlignmentNode()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
