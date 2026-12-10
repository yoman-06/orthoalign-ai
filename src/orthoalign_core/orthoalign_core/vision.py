"""vision.py — STUB for testing without a model.

Set params.yaml -> perception_node -> stub_mode: true to activate.
When a real model is chosen, replace measure() only.
"""
import numpy as np

STUB_STATE = {'surge_px': 10.0, 'sway_px': -8.0, 'heave_px': 0.0,
              'roll_rad': 0.0, 'pitch_rad': 0.0, 'yaw_rad': 0.05}


def measure(bgr, view):
    # TODO: replace with real model. This stub returns a mask + fixed measures.
    h, w = bgr.shape[:2]
    mask = np.zeros((h, w), dtype=np.uint8)
    mask[h // 4: 3 * h // 4, w // 4: 3 * w // 4] = 1
    out = {'mask': mask}
    if view == 'top':
        out.update({'surge_px': STUB_STATE['surge_px'], 'sway_px': STUB_STATE['sway_px'],
                    'yaw_rad': STUB_STATE['yaw_rad']})
    else:
        out.update({'heave_px': STUB_STATE['heave_px'], 'roll_rad': STUB_STATE['roll_rad'],
                    'pitch_rad': STUB_STATE['pitch_rad']})
    return out