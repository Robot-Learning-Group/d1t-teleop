# Imitation learning (ACT) on the D1-T

Task so far: from the stowed pose, unfold the arm until the wrist camera (RealSense D405) sees the weld bead at the
image centre from about 0.2 m. Script comments are in Japanese.

| Where | File | What |
|---|---|---|
| Go2 onboard PC | `onboard/rs_stream.cpp` | Streams the D405 colour (JPEG) and depth (16-bit PNG) at 30 Hz over TCP 5405 |
| Teleop PC | `scripts/record_demo.py` | GELLO teleop that also records episodes to `~/d1_demos/<task>/` |
| Teleop PC | `scripts/cam_view.py` | Live wrist view with a guide line and distance, for ending every demo the same way |
| Teleop PC | `scripts/run_policy.py` | Runs a trained policy on the D1 (**dry run unless `--live`**), with speed / jump / time / distance limits |
| GPU machine | `training/convert_demos.py` | Raw episodes -> LeRobot dataset (`--depth` adds a fixed-scale depth image) |
| GPU machine | `training/train_v12.sh` | Example training run (RGB, then RGB + depth) |
| GPU machine | `training/eval_openloop.py` | Compares policy output with recorded episodes, without the robot |
| GPU machine | `training/policy_lib.py`, `policy_server.py` | Loads a checkpoint and serves it over TCP 5406 |

## Setup

- Onboard PC: needs librealsense2 (the one under `/opt/ros/noetic` was used) and OpenCV.
  `g++ -O2 -std=c++17 onboard/rs_stream.cpp -o rs_stream` plus the include / link flags for those two libraries.
- GPU machine: Python 3.12 with `lerobot` 0.7.0. The files in `training/` are meant to sit in one working directory
  (`~/d1_act`), next to `demos_raw/`, `datasets/` and `outputs/`.

## Flow

1. Onboard PC: `./rs_stream`
2. Record: `uv run python scripts/record_demo.py --gello-port /dev/ttyUSB0 --nic enp2s0 --task <task> --camera-host <onboard ip> --live`
3. Copy `~/d1_demos/<task>` to the GPU machine, then `convert_demos.py --src ... --out datasets/<name> --task "..."` and `lerobot-train`
4. GPU machine: `python policy_server.py outputs/<name>/checkpoints/last/pretrained_model`
5. Dry run: `uv run python scripts/run_policy.py --nic enp2s0 --camera-host <onboard ip> --policy-host <gpu ip> --name <name>`, then add `--live`

## Results so far (2026-12-10)

- 10 demos with the part at one position: 6 of 6 runs arrived (about 3.3 s, 0.208-0.213 m at the image centre).
  With the part moved 5 cm the policy did not adapt.
- 31 demos with the part at three positions: failed on the robot (with the part near, it ended 0.07 m from the plate).
  The likely reason is that the demo paths split by position before the part was in view. The next step is to record demos
  in two stages: unfold to a common viewing pose, then approach using the image. `--min-dist-m` was added after this.
