"""Model-dependent part. ONLY file to change when the perception model is chosen.

measure(bgr, view) must return None (no usable detection) or a dict with:
  'mask'  : uint8 HxW (0 background, 1 bone)
  keys among surge_px, sway_px, heave_px, roll_rad, pitch_rad, yaw_rad
Expected from view 'top'  : surge_px, sway_px, yaw_rad
Expected from view 'side' : heave_px, roll_rad, pitch_rad (surge_px optional)
A missing key means "not measured".
"""


def measure(bgr, view):
    # TODO: load weights, preprocess (same as training), infer, OpenCV axes -> measures
    return None
