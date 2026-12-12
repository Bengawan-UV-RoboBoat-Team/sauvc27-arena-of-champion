"""FlareDetector dari repo AUV, dengan rentang dan parameter dari params.yaml (bagian vision).

Repo AUV dicari di $SAUVC_WIN (default ~/sauvc-27-win). Sama dengan yang dibuat vision_node.
"""
import os
import sys

import yaml

REPO = os.path.expanduser(os.environ.get('SAUVC_WIN', '~/sauvc-27-win'))
sys.path.insert(0, os.path.join(REPO, 'sauvc_ws/src/vision'))
from vision.hsv import FlareDetector  # noqa: E402


def params():
    with open(os.path.join(REPO, 'sauvc_ws/src/bringup/config/params.yaml')) as f:
        return yaml.safe_load(f)['vision']['ros__parameters']


def make():
    p = params()
    return FlareDetector(
        {f'flare_{c}': p[f'hsv_flare_{c}'] for c in ('red', 'yellow', 'blue')},
        thick={'flare_red': p['hsv_orange_flare'],
               'flare_yellow': list(p['hsv_orange_flare']) + list(p['hsv_drum_red'])},
        min_len=int(p['hsv_flare_min_len']), max_tilt_deg=float(p['hsv_flare_max_tilt_deg']),
        max_width=float(p['hsv_flare_max_width']), width_frac=float(p['hsv_flare_width_frac']),
        min_aspect=float(p['hsv_flare_min_aspect']), min_fill=float(p['hsv_flare_min_fill']))
