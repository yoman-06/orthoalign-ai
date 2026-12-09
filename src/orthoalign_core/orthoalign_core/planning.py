"""Correction plan maths. Pure numpy, no ROS: easy to test.
Axis order: [surge, sway, heave, roll, pitch, yaw]. Poses in m/rad, image errors in px/rad.
"""
import numpy as np


def within_tolerance(e_img, tol_px, tol_rad):
    e = np.asarray(e_img, dtype=float)
    return bool(np.all(np.abs(e[:3]) <= tol_px) and np.all(np.abs(e[3:]) <= tol_rad))


def check_limits(pose, limits):
    return bool(np.all(np.abs(pose) <= limits))


def target_pose(pose, e_img, scale):
    """Final pose that cancels the error: pose - scale * e_img (scale holds sign + unit)."""
    return np.asarray(pose, float) - np.asarray(scale, float) * np.asarray(e_img, float)


def next_pose(pose, target, kp, step_max):
    """One bounded step toward the target."""
    pose = np.asarray(pose, float)
    return pose + np.clip(kp * (np.asarray(target, float) - pose), -step_max, step_max)


def compute_plan(pose0, e_img, scale, kp, step_max, limits, max_steps=50, eps=1e-4):
    """Return (steps, target, reason). steps is None if the target is out of limits."""
    target = target_pose(pose0, e_img, scale)
    if not check_limits(target, limits):
        return None, target, 'target out of limits'
    steps, pose = [], np.asarray(pose0, float).copy()
    for _ in range(max_steps):
        if np.all(np.abs(target - pose) < eps):
            break
        pose = next_pose(pose, target, kp, step_max)
        steps.append(pose.copy())
    return steps, target, ''
