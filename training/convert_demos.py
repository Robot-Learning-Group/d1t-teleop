"""record_demo.py の記録(~/d1_demos/<task>/ep_NNNN)を LeRobot 形式(v3.0)のデータセットにする。2026-12-08

    .venv/bin/python convert_demos.py --src demos_raw/unfold_to_bead --out datasets/unfold_rgb  --task "..."            # カラーだけ
    .venv/bin/python convert_demos.py --src demos_raw/unfold_to_bead --out datasets/unfold_rgbd --task "..." --depth    # カラー + 深度

  observation.state        : D1 の関節角 J0..J5 [度](グリッパーは固定なので入れない)
  action                   : リーダーの関節角 J0..J5 [度](その周期に D1 へ送った目標)
  observation.images.wrist : 手先カメラのカラー(480x640)
  observation.images.wrist_depth (--depth のとき): 深度を、カラーと同じ画素の並びに置き直し、**距離と明るさの対応を固定**した
      3チャンネルの画像(--near m → 255、--far m → 1、測れない・範囲外 → 0。フレームごとの正規化はしない)
始めの静止は、動き出し(リーダーが最初の姿勢から2度以上動いた時点)の --lead-in 秒前より前を捨てる(12/10: 実演ごとに 1.4〜3.2秒と
ばらつき、方策が「いつ動き出すか」を決められず、動き出しの時刻のずれが大きな誤差になった)。
記録の行のうち、カメラ画像が無い行は捨てる。1行 = 1/30 秒として扱う(実際の間隔は data.npz の t)。
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset

ap = argparse.ArgumentParser()
ap.add_argument("--src", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--task", required=True)
ap.add_argument("--depth", action="store_true")
ap.add_argument("--near", type=float, default=0.07)
ap.add_argument("--far", type=float, default=0.50)
ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--lead-in", type=float, default=0.5, help="動き出しの何秒前から使うか(それより前の静止は捨てる)。負なら捨てない")
a = ap.parse_args()


def depth_image(png_path, cam, shape):
    """深度(PNG) → カラーの画素の並びに置き直した、距離固定の明るさ画像(HxWx3 uint8)。"""
    d = cv2.imread(str(png_path), cv2.IMREAD_UNCHANGED).astype(np.float32) * cam["depth_unit_m"]
    fx, fy, cx, cy = cam["color_fx_fy_cx_cy"]
    dfx, dfy, dcx, dcy = cam["depth_fx_fy_cx_cy"]
    # カラーの画素 (u,v) に対応する深度の画素: u_d = dfx * (u - cx) / fx + dcx(視点は同じ。レンズのゆがみは無視)
    M = np.array([[dfx / fx, 0, dcx - dfx * cx / fx], [0, dfy / fy, dcy - dfy * cy / fy]], np.float32)
    d = cv2.warpAffine(d, M, (shape[1], shape[0]), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP, borderValue=0)
    g = np.zeros(d.shape, np.uint8)
    ok = (d >= a.near) & (d <= a.far)
    g[ok] = np.round(255 - (d[ok] - a.near) / (a.far - a.near) * 254).astype(np.uint8)
    return np.repeat(g[:, :, None], 3, 2)


names = [f"j{i}" for i in range(6)]
img = {"dtype": "video", "shape": (480, 640, 3), "names": ["height", "width", "channels"]}
features = {"observation.state": {"dtype": "float32", "shape": (6,), "names": names},
            "action": {"dtype": "float32", "shape": (6,), "names": names},
            "observation.images.wrist": img}
if a.depth:
    features["observation.images.wrist_depth"] = img
ds = LeRobotDataset.create(repo_id="local/" + Path(a.out).name, fps=a.fps, features=features, root=a.out, robot_type="unitree_d1",
                           use_videos=True, image_writer_threads=4)
n_ep = n_fr = 0
for ep in sorted(Path(a.src).glob("ep_*")):
    meta = json.loads((ep / "meta.json").read_text())
    if "camera" not in meta:
        print(ep.name, "カメラなし: 飛ばす")
        continue
    d = np.load(ep / "data.npz")
    i0 = 0
    if a.lead_in >= 0:
        lead = np.rad2deg(d["leader"][:, :6])
        mv = np.nonzero(np.abs(lead - lead[0]).max(1) > 2.0)[0]
        if len(mv):
            i0 = max(0, int(mv[0] - a.lead_in * a.fps))
    n0 = n_fr
    for i in range(i0, len(d["t"])):
        k = int(d["cam_idx"][i])
        if k < 0:
            continue
        rgb = cv2.cvtColor(cv2.imread(str(ep / "color" / f"{k:06d}.jpg")), cv2.COLOR_BGR2RGB)
        fr = {"observation.state": d["state_deg"][i, :6].astype(np.float32),
              "action": np.rad2deg(d["leader"][i, :6]).astype(np.float32),
              "observation.images.wrist": rgb, "task": a.task}
        if a.depth:
            fr["observation.images.wrist_depth"] = depth_image(ep / "depth" / f"{k:06d}.png", meta["camera"], rgb.shape)
        ds.add_frame(fr)
        n_fr += 1
    ds.save_episode()
    n_ep += 1
    print(ep.name, "→", n_fr - n0, "行(始めの", i0, "行を捨てた)")
ds.finalize()
print(f"{a.out}: {n_ep} エピソード, {n_fr} フレーム")
