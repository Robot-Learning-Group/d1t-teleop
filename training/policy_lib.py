"""学習済みの ACT を読み込み、(関節角, カラー画像[, 深度画像]) から行動のまとまり(chunk)を出す。2026-12-10"""
import json
from pathlib import Path

import cv2
import numpy as np
import torch
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors

NEAR, FAR = 0.07, 0.50     # convert_demos.py の既定と同じにすること


def depth_image(depth_counts, unit_m, color_k, depth_k, shape=(480, 640)):
    """convert_demos.py の depth_image と同じ処理(深度 → カラーの画素の並び、距離固定の明るさ、3チャンネル)。"""
    d = depth_counts.astype(np.float32) * unit_m
    fx, fy, cx, cy = color_k
    dfx, dfy, dcx, dcy = depth_k
    M = np.array([[dfx / fx, 0, dcx - dfx * cx / fx], [0, dfy / fy, dcy - dfy * cy / fy]], np.float32)
    d = cv2.warpAffine(d, M, (shape[1], shape[0]), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP, borderValue=0)
    g = np.zeros(d.shape, np.uint8)
    ok = (d >= NEAR) & (d <= FAR)
    g[ok] = np.round(255 - (d[ok] - NEAR) / (FAR - NEAR) * 254).astype(np.uint8)
    return np.repeat(g[:, :, None], 3, 2)


class Policy:
    def __init__(self, path, device="cuda"):
        path = str(Path(path))
        self.policy = ACTPolicy.from_pretrained(path).to(device).eval()
        self.pre, self.post = make_pre_post_processors(self.policy.config, pretrained_path=path)
        self.device = device
        cfg = json.loads((Path(path) / "config.json").read_text())
        self.uses_depth = "observation.images.wrist_depth" in cfg["input_features"]
        self.chunk_size = cfg["chunk_size"]

    @torch.no_grad()
    def chunk(self, state_deg, rgb, depth_rgb=None, task=""):
        """state_deg: (6,) [度]。rgb / depth_rgb: HxWx3 uint8(RGB)。戻り値: (chunk_size, 6) [度]。"""
        img = lambda a: torch.from_numpy(a).permute(2, 0, 1).float().div(255.0)
        obs = {"observation.state": torch.from_numpy(np.asarray(state_deg, np.float32)),
               "observation.images.wrist": img(rgb), "task": task}
        if self.uses_depth:
            obs["observation.images.wrist_depth"] = img(depth_rgb)
        out = self.policy.predict_action_chunk(self.pre(obs))
        out = self.post(out)
        return out.squeeze(0).float().cpu().numpy()
