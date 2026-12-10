"""Measured wrist-camera envelope shared by both collision scenes."""

import json
import math
from pathlib import Path


def specification(frame_path, margin_mm=5.0):
    if not math.isfinite(margin_mm) or margin_mm < 0:
        raise ValueError('Margin must be finite and nonnegative')
    frame = json.loads(Path(frame_path).read_text())
    arm = frame.get('arm', 'left')
    tip = frame[f'{arm}_link6_T_jaw_midpoint_translation_m']
    if len(tip) != 3 or not all(math.isfinite(v) for v in tip):
        raise ValueError('Invalid Link6-to-jaw-tip translation')
    # From the nearly closed jaw-tip midpoint: 100..150 mm toward the wrist,
    # centered 60 mm across the jaws, and 36..100 mm above the jaw plane.
    # At the measured folded pose, Link6 +X points toward the tips and +Z up.
    bounds_mm = [[-150-margin_mm, -100+margin_mm],
                 [-30-margin_mm, 30+margin_mm],
                 [36-margin_mm, 100+margin_mm]]
    center_from_tip_mm = [(lo+hi)/2 for lo, hi in bounds_mm]
    return {
        'id': arm+'_wrist_camera_housing',
        'link_name': 'link6',
        'shape': 'box',
        'margin_mm': margin_mm,
        'measured_bounds_from_jaw_tip_mm': [[-150, -100], [-30, 30], [36, 100]],
        'collision_bounds_from_jaw_tip_mm': bounds_mm,
        'center_from_jaw_tip_mm': center_from_tip_mm,
        'center_link6_m': [tip[i] + center_from_tip_mm[i]/1000 for i in range(3)],
        'dimensions_m': [(hi-lo)/1000 for lo, hi in bounds_mm],
        'touch_links': ['link6'],
    }
