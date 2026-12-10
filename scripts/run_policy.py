"""Run a trained policy (ACT on the GPU machine) on the D1-T. Dry run by default. 2026-12-10

    # GPU machine:  cd ~/d1_act && .venv/bin/python policy_server.py outputs/v1_rgb/checkpoints/last/pretrained_model
    # onboard PC :  ~/riku_rs/rs_stream
    # dry run (reads the D1 and the camera, asks the policy, sends nothing, logs what it would send)
    uv run python scripts/run_policy.py --nic enp2s0 --camera-host 192.168.123.18 --policy-host 192.168.11.10 --name v1_rgb
    # live
    ... --live

Type Enter (or Ctrl-C) at any time to stop: commands stop and the D1 holds its last target.

How it moves
  - Same send timing as record_demo.py: one command right after each D1 feedback (30 Hz), nothing while the feedback is stalled.
  - The policy returns a chunk of future targets (100 steps). A new chunk is requested every --replan steps in a background
    thread; when it arrives, the steps that have already passed are skipped.
  - Safety limits on every command:
      * joint speed <= --max-speed-deg (the target moves toward the policy's output at most this fast; default = the teleop's)
      * D1 joint limits (D1TRobot)
      * stop if the policy's target is more than --max-jump-deg from where the D1 is (a wild output)
      * stop after --max-time seconds
      * stop if the wrist camera's distance at the image centre drops below --min-dist-m
      * refuse to start unless the D1 is within --start-tol-deg of --start-pose (the stowed pose the demos start from)
  - The gripper is held where it is (minus --gripper-squeeze-deg), as in record_demo.py.
  - Finishes by itself when the D1 has moved and then stayed within 1.5 deg for --done-still-s.

Output: <out>/<name>/run_NNN/{log.csv, result.json, final.jpg, final_depth.png}
    result.json: time from start to arrival, final joint angles, distance at the image centre (for comparing with the
    angle-specified unfold).
"""

import json
import select
import socket
import struct
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np
import tyro

from d1t_teleop.camera_client import CameraClient
from d1t_teleop.config import D1TConfig
from d1t_teleop.d1t_robot import D1TRobot

REQ = struct.Struct("<4s6ff4f4fII")


@dataclass
class Args:
    camera_host: str
    policy_host: str
    name: str
    """Label for the output folder (e.g. the policy name)."""

    nic: str = "eth0"
    live: bool = False
    policy_port: int = 5406
    out: str = "~/d1_policy_runs"
    replan: int = 15
    """Ask for a new chunk every this many steps (30 steps = 1 s)."""

    max_speed_deg: float = 100.0
    """Same as the teleop the demos were recorded with (D1TConfig). Slower than that and the D1 falls behind the policy."""

    max_jump_deg: float = 90.0
    """In the demos the leader was up to 68 deg ahead of the D1 (12/10, unfold_v1), so the policy's target normally is too."""

    max_time: float = 20.0
    start_pose: Tuple[float, float, float, float, float, float] = (0.0, -88.0, 90.0, 5.0, 3.0, -5.0)
    start_tol_deg: float = 20.0
    gripper_squeeze_deg: float = 3.0
    done_still_s: float = 2.0
    min_dist_m: float = 0.13
    """Stop if the wrist camera sees the surface at the image centre closer than this (12/10: a policy trained on
    three part positions went to the 'far' pose with the part 'near' and ended 0.07 m from the plate)."""

    max_send_lag_ms: float = 8.0


class PolicyClient:
    """Asks the policy server for chunks in a background thread."""

    def __init__(self, host: str, port: int):
        self._sock = socket.create_connection((host, port), timeout=5.0)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._lock = threading.Lock()
        self._req = None                # (step, state_deg, frame)
        self._res = None                # (step the observation was taken at, chunk [n,6] deg, round trip ms, inference ms)
        self._wake = threading.Event()
        self.error: Optional[str] = None
        self.busy = False
        threading.Thread(target=self._run, daemon=True).start()

    def request(self, step: int, state_deg: np.ndarray, frame) -> None:
        with self._lock:
            self._req = (step, state_deg.copy(), frame)
            self.busy = True
        self._wake.set()

    def take(self):
        with self._lock:
            r, self._res = self._res, None
            return r

    def _read(self, n: int) -> bytes:
        b = bytearray()
        while len(b) < n:
            k = self._sock.recv(n - len(b))
            if not k:
                raise ConnectionError("policy server closed the connection")
            b += k
        return bytes(b)

    def _run(self) -> None:
        try:
            while True:
                self._wake.wait()
                self._wake.clear()
                with self._lock:
                    req, self._req = self._req, None
                if req is None:
                    continue
                step, state, f = req
                t0 = time.perf_counter()
                self._sock.sendall(REQ.pack(b"REQ1", *map(float, state), f.depth_unit, *f.intrinsics, *f.depth_intrinsics,
                                            len(f.jpeg), len(f.png)) + f.jpeg + f.png)
                n, ms = struct.unpack("<If", self._read(8))
                chunk = np.frombuffer(self._read(n * 6 * 4), "<f4").reshape(n, 6).astype(float)
                with self._lock:
                    self._res = (step, chunk, (time.perf_counter() - t0) * 1000, ms)
                    self.busy = False
        except Exception as e:  # noqa: BLE001
            self.error = repr(e)


def key_pressed() -> bool:
    if select.select([sys.stdin], [], [], 0)[0]:
        return bool(sys.stdin.readline())
    return False


def main(args: Args) -> None:
    base = Path(args.out).expanduser() / args.name
    base.mkdir(parents=True, exist_ok=True)
    out = base / f"run_{len(list(base.glob('run_*'))) + 1:03d}"

    cam = CameraClient(args.camera_host)
    t0 = time.time()
    while cam.latest() is None:
        if time.time() - t0 > 3.0:
            raise RuntimeError(f"No camera frame from {args.camera_host} ({cam.error}). Is rs_stream running there?")
        time.sleep(0.05)
    pol = PolicyClient(args.policy_host, args.policy_port)

    last_fb = [0.0]
    cfg = D1TConfig(nic=args.nic, max_joint_speed_deg=args.max_speed_deg)
    robot = D1TRobot(cfg, dry_run=not args.live, on_state=lambda t, deg: last_fb.__setitem__(0, t))
    if not args.live:
        robot.send_deg = lambda deg: None
    t0 = time.time()
    while not robot.has_state():
        if time.time() - t0 > 3.0:
            raise RuntimeError("No D1 state received. Run scripts/probe_d1.py first.")
        time.sleep(0.05)
    state = robot.get_state_deg()
    start = np.array(args.start_pose)
    off = np.abs(state[:6] - start).max()
    print("D1 now  [deg]:", np.round(state[:6], 1), " gripper", round(float(state[6]), 1))
    if off > args.start_tol_deg:
        raise SystemExit(f"Not starting: the D1 is {off:.0f} deg from the start pose {start} (limit {args.start_tol_deg:.0f}). "
                         "Bring it to the stowed pose first.")
    hold_deg = float(np.clip(state[6] - args.gripper_squeeze_deg, cfg.gripper_lower_deg, cfg.gripper_upper_deg))
    grip = robot._gripper_deg_to_normalized(hold_deg)
    print(f"gripper held at {hold_deg:.1f} deg.  " + ("LIVE: commands will be sent." if args.live else "dry run: nothing is sent."))
    print("Enter or Ctrl-C = stop")

    out.mkdir()
    log = open(out / "log.csv", "w")
    log.write("t,step," + ",".join(f"s{i}" for i in range(6)) + "," + ",".join(f"a{i}" for i in range(6)) + ","
              + ",".join(f"c{i}" for i in range(6)) + ",sent,chunk_age_steps,rt_ms,infer_ms\n")
    robot.reset_command_history()
    # the speed limit in D1TRobot works from the last command: start it at the current pose
    robot._last_cmd = np.append(np.deg2rad(state[:6]), grip)

    chunk, chunk_step, step, rt_ms, inf_ms = None, 0, 0, 0.0, 0.0
    hist, why, t_start, t_arrive = [], "", time.time(), None
    f0 = cam.latest()
    pol.request(0, state[:6], f0)
    try:
        while True:
            fresh = robot.wait_for_state()
            state = robot.get_state_deg()
            now = time.time()
            fb_age = (time.perf_counter() - last_fb[0]) * 1000
            if key_pressed():
                why = "stopped by the operator"
                break
            if now - t_start > args.max_time:
                why = f"time limit {args.max_time:.0f} s"
                break
            if pol.error or cam.error:
                why = f"lost the policy server or the camera ({pol.error or cam.error})"
                break
            if cam.age() > 0.3:
                why = f"camera frame {cam.age():.1f} s old"
                break
            if step % 3 == 0:
                fr = cam.latest()
                dm = cv2.imdecode(np.frombuffer(fr.png, np.uint8), cv2.IMREAD_UNCHANGED)
                hh, ww = dm.shape
                cc = dm[hh // 2 - 12:hh // 2 + 12, ww // 2 - 12:ww // 2 + 12]
                vv = cc[cc > 0]
                if len(vv) > 50 and float(np.median(vv)) * fr.depth_unit < args.min_dist_m:
                    why = f"too close: {float(np.median(vv)) * fr.depth_unit:.3f} m at the image centre (limit {args.min_dist_m:.2f})"
                    break
            r = pol.take()
            if r is not None:
                chunk_step, chunk, rt_ms, inf_ms = r
            if not fresh:
                continue  # feedback stalled: send nothing (see record_demo.py)
            if chunk is None:
                continue  # waiting for the first chunk; the D1 holds
            i = step - chunk_step
            a = chunk[min(i, len(chunk) - 1)]
            jump = np.abs(a - state[:6]).max()
            if jump > args.max_jump_deg:
                why = f"policy target {jump:.0f} deg away from the D1 (limit {args.max_jump_deg:.0f}): {np.round(a, 0)}"
                break
            sent = fb_age <= args.max_send_lag_ms
            if sent:
                robot.command_joint_state(np.append(np.deg2rad(a), grip))
            c = np.rad2deg(robot._last_cmd[:6])
            log.write(f"{now:.3f},{step}," + ",".join(f"{v:.2f}" for v in state[:6]) + "," + ",".join(f"{v:.2f}" for v in a) + ","
                      + ",".join(f"{v:.2f}" for v in c) + f",{int(sent)},{i},{rt_ms:.0f},{inf_ms:.0f}\n")
            step += 1
            if step % args.replan == 0 and not pol.busy:
                pol.request(step, state[:6], cam.latest())
            # arrival: moved away from the start, then still. In a dry run the D1 never moves, so look at the target instead.
            hist.append(state[:6].copy() if args.live else c.copy())
            m = int(args.done_still_s * cfg.feedback_hz)
            if len(hist) > m:
                w = np.array(hist[-m:])
                if np.abs(hist[-1] - hist[0]).max() >= 20.0 and (w.max(0) - w.min(0)).max() <= 1.5:
                    t_arrive = now - args.done_still_s
                    why = "arrived (still for %.0f s)" % args.done_still_s
                    break
    except KeyboardInterrupt:
        why = "stopped by the operator (Ctrl-C)"
    log.close()
    f = cam.latest()
    (out / "start.jpg").write_bytes(f0.jpeg)
    (out / "final.jpg").write_bytes(f.jpeg)
    (out / "final_depth.png").write_bytes(f.png)
    res = {"name": args.name, "live": args.live, "ended": why, "steps": step,
           "time_to_arrive_s": None if t_arrive is None else round(t_arrive - t_start, 2),
           "final_state_deg": [round(float(v), 1) for v in robot.get_state_deg()[:6]],
           "final_target_deg": [round(float(v), 1) for v in np.rad2deg(robot._last_cmd[:6])],
           "last_round_trip_ms": round(rt_ms), "last_inference_ms": round(inf_ms), "max_speed_deg": args.max_speed_deg,
           "depth_unit_m": f.depth_unit}
    (out / "result.json").write_text(json.dumps(res, ensure_ascii=False, indent=1))
    print(f"\nended: {why}")
    print(json.dumps(res, ensure_ascii=False))
    print(f"saved to {out}")


if __name__ == "__main__":
    main(tyro.cli(Args))
