"""Live view of the wrist camera while scripts/record_demo.py runs: for lining up the end pose the same way every time. 2026-12-10

    /usr/bin/python3 -s scripts/cam_view.py [--target 0.20] [--line-x 0.5]

Run with the system Python (needs OpenCV with a GUI; the teleop venv has none). record_demo.py writes its newest camera frame
to /dev/shm about 10 times a second; this only reads those files, so it cannot slow the teleop loop.

Shown: the colour image, a vertical guide line (put the weld bead = the foot of the upright plate on it), a centre box, and
the distance at the centre from the depth image. The numbers turn green when the distance is within --tol of --target.
q or Esc quits.
"""
import argparse
import os
import time

import cv2
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--target", type=float, default=0.20, help="wanted distance at the centre [m]")
ap.add_argument("--tol", type=float, default=0.015)
ap.add_argument("--line-x", type=float, default=0.5, help="guide line position, fraction of the image width")
ap.add_argument("--depth-unit", type=float, default=0.001)
a = ap.parse_args()
J, D = "/dev/shm/d1_cam.jpg", "/dev/shm/d1_cam_depth.png"
cv2.namedWindow("wrist camera", cv2.WINDOW_NORMAL)
cv2.resizeWindow("wrist camera", 960, 720)
while True:
    img = cv2.imread(J) if os.path.exists(J) else None
    if img is None:
        img = np.zeros((480, 640, 3), np.uint8)
        cv2.putText(img, "waiting for record_demo.py ...", (40, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
    else:
        h, w = img.shape[:2]
        age = time.time() - os.path.getmtime(J)
        dist = None
        dep = cv2.imread(D, cv2.IMREAD_UNCHANGED) if os.path.exists(D) else None
        if dep is not None:
            dh, dw = dep.shape
            c = dep[dh // 2 - 12:dh // 2 + 12, dw // 2 - 12:dw // 2 + 12]   # the depth image's centre ~ the colour centre
            v = c[c > 0]
            if len(v) > 50:
                dist = float(np.median(v)) * a.depth_unit
        ok = dist is not None and abs(dist - a.target) <= a.tol
        col = (0, 220, 0) if ok else (0, 200, 255)
        x = int(w * a.line_x)
        cv2.line(img, (x, 0), (x, h), col, 1)
        cv2.rectangle(img, (w // 2 - 40, h // 2 - 40), (w // 2 + 40, h // 2 + 40), col, 2)
        txt = "dist --" if dist is None else f"dist {dist:.3f} m  ({(dist - a.target) * 100:+.1f} cm)"
        cv2.putText(img, txt, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5)
        cv2.putText(img, txt, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 2)
        cv2.putText(img, f"target {a.target:.2f} m", (12, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        if age > 1.0:
            cv2.putText(img, f"STALE {age:.0f} s (record_demo.py stopped?)", (12, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.imshow("wrist camera", img)
    if cv2.waitKey(60) & 0xFF in (ord("q"), 27):
        break
