"""学習済みの方策を TCP で使えるようにする(実機側の scripts/run_policy.py から呼ぶ)。2026-12-10

    .venv/bin/python policy_server.py outputs/v1_rgb/checkpoints/last/pretrained_model [ポート=5406]

要求: "REQ1" | float32 x6 関節角[度] | float32 深度1目盛り[m] | float32 x4 カラーの fx,fy,cx,cy | float32 x4 深度の fx,fy,cx,cy |
      uint32 JPEG の長さ | uint32 PNG の長さ | JPEG | PNG(深度。方策が深度を使わないなら長さ 0 でよい)
応答: uint32 行数 | float32 推論にかかった時間[ms] | float32 x(行数*6) 行動[度]
"""
import socket
import struct
import sys
import time

import cv2
import numpy as np

from policy_lib import Policy, depth_image

H = struct.Struct("<4s6ff4f4fII")


def read(c, n):
    b = bytearray()
    while len(b) < n:
        k = c.recv(n - len(b))
        if not k:
            raise ConnectionError
        b += k
    return bytes(b)


p = Policy(sys.argv[1])
port = int(sys.argv[2]) if len(sys.argv) > 2 else 5406
p.chunk(np.zeros(6), np.zeros((480, 640, 3), np.uint8), np.zeros((480, 640, 3), np.uint8))   # 1回目は遅いので先に回す
s = socket.socket()
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("0.0.0.0", port))
s.listen(1)
print(f"policy {sys.argv[1]}  depth={p.uses_depth}  chunk={p.chunk_size}  listening on {port}", flush=True)
while True:
    c, addr = s.accept()
    c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    print("client", addr, flush=True)
    n = 0
    try:
        while True:
            f = H.unpack(read(c, H.size))
            if f[0] != b"REQ1":
                raise ConnectionError("bad header")
            state, unit, ck, dk, jl, pl = f[1:7], f[7], f[8:12], f[12:16], f[16], f[17]
            jpeg, png = read(c, jl), read(c, pl)
            t0 = time.perf_counter()
            rgb = cv2.cvtColor(cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
            dep = None
            if p.uses_depth:
                dep = depth_image(cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_UNCHANGED), unit, ck, dk)
            a = p.chunk(np.array(state), rgb, dep).astype("<f4")
            ms = (time.perf_counter() - t0) * 1000
            c.sendall(struct.pack("<If", len(a), ms) + a.tobytes())
            n += 1
    except (ConnectionError, struct.error):
        print(f"client gone after {n} requests", flush=True)
    finally:
        c.close()
