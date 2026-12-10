"""記録に対して方策の出力を比べる(機体は動かさない)。各時点で方策が出す行動のまとまりと、実演の行動との差[度]。

    .venv/bin/python eval_openloop.py outputs/v1_rgb/checkpoints/last/pretrained_model demos_raw/unfold_v1/ep_0002 [...]
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np

from policy_lib import Policy, depth_image

p = Policy(sys.argv[1])
np.set_printoptions(suppress=True, linewidth=170)
for ep in sys.argv[2:]:
    ep = Path(ep)
    cam = json.loads((ep / "meta.json").read_text())["camera"]
    d = np.load(ep / "data.npz")
    act = np.rad2deg(d["leader"][:, :6])
    errs = []
    for i in range(0, len(act) - 1, 15):
        k = int(d["cam_idx"][i])
        if k < 0:
            continue
        rgb = cv2.cvtColor(cv2.imread(str(ep / "color" / f"{k:06d}.jpg")), cv2.COLOR_BGR2RGB)
        dep = None
        if p.uses_depth:
            dep = depth_image(cv2.imread(str(ep / "depth" / f"{k:06d}.png"), -1), cam["depth_unit_m"], cam["color_fx_fy_cx_cy"], cam["depth_fx_fy_cx_cy"])
        c = p.chunk(d["state_deg"][i, :6], rgb, dep)
        n = min(len(c), len(act) - i)
        e = np.abs(c[:n] - act[i:i + n])
        errs.append((i / 30, e[0].max(), e[:30].max(), e.max()))
    errs = np.array(errs)
    print(f"{ep.parent.name}/{ep.name}: 時点{len(errs)}個  直後の行動の差 最大{errs[:,1].max():.1f}度  1秒先までの差 最大{errs[:,2].max():.1f}度  "
          f"chunk全体(最大{p.chunk_size}行)の差 最大{errs[:,3].max():.1f}度  最後の行動(chunkの末尾) {np.round(c[n-1],0)} 実演の最後 {np.round(act[-1],0)}")
