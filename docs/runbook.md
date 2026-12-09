# Runbook

Run Ubuntu commands from the repository root. The default motion image is `k1-video-teleop:local`. Set `K1_MOTION_IMAGE` to select an already built image. Rendered examples and documentation can be opened offline.

## Isolated Ubuntu verification

```bash
bash tools/setup_model.sh
docker build -f Dockerfile.motion -t k1-video-teleop:local .
docker run --rm --network none -v "$PWD:/opt/k1-motion:ro" \
  -e PYTHONDONTWRITEBYTECODE=1 k1-video-teleop:local \
  python3 -m unittest discover -s tests -v
bash tools/k1_motion.sh smoke
```

The model setup needs Git access to the official upstream and rechecks the pinned commit and checksums on every call. The motion image uses an immutable ROS Jazzy base image, installs the Jazzy Zenoh RMW from apt, and installs MuJoCo 3.5.0. The smoke, offline replay, and ROS replay containers run on their own loopback stack with no host ports.

Using the smoke run directory printed by the launcher:

```bash
run=artifacts/k1-smoke-REPLACE_ME
snapshot=$(bash tools/k1_motion.sh snapshot "$run")
bash tools/k1_motion.sh replay "$snapshot" "$snapshot/replay-ubuntu.jsonl"
bash tools/k1_motion.sh replay-ros "$snapshot"
```

A snapshot copies complete lines from the simulation trace, publish trace and pose recording, in that order. Offline replay reports accepted frames and joint-limit violations. ROS replay writes a separate run with stamp matches, latency and watchdog timing. Run directories and raw records are local to `artifacts/`.

## iPad capture and Ubuntu panel

1. Open `ios/K1ARKit.xcodeproj` on a Mac with Xcode. Choose the K1ARKit scheme and a supported iPad running iPadOS 18 or later. Select your own signing team in Xcode, or add `DEVELOPMENT_TEAM = YOUR_TEAM_ID` to the ignored `ios/K1ARKit.local.xcconfig`.
2. Build and run. For a device-SDK build without signing, use:
   ```bash
   xcodebuild -project ios/K1ARKit.xcodeproj -scheme K1ARKit \
     -destination 'generic/platform=iOS' CODE_SIGNING_ALLOWED=NO build
   ```
3. On Ubuntu, select the LAN address used by the iPad and its source address. Substitute the two documentation addresses below:
   ```bash
   export UBUNTU_IP=192.0.2.10 IPAD_IP=192.0.2.20
   bash tools/k1_motion.sh live
   ```
4. In the app, enter the Ubuntu address and UDP port `8210`. Stand where both shoulders are visible for calibration. Use Full Body · ARKit with the full body in view, or Upper Body · LiDAR when both arms are visible in the upper-body frame on a scene-depth capable iPad. Choose Start in the app.
5. Optionally, in the Ubuntu desktop session with `DISPLAY` and `XAUTHORITY` set, start the panel for the printed run. Enable the app’s video preview to connect TCP 8211.
   ```bash
   bash tools/k1_motion.sh panel artifacts/k1-live-REPLACE_ME
   ```

Choose Stop in the app to end capture. `bash tools/k1_motion.sh stop` stops the project’s native receiver. If the optional panel is running, `docker stop k1-video-teleop-panel` ends it. Keep the native pose and display ports available on the chosen host address.

Use live mode on a trusted, isolated LAN. The pose and optional JPEG streams are plaintext. The sender IP filter is a network boundary, so keep the published host ports off shared or Internet-facing interfaces. The separate Compose sensor router is also for a trusted LAN. The direct native capture and ROS adapter commands default to loopback. A non-loopback bind requires an explicit sender with `--peer`.

Release builds start capture only when the operator selects Start. The command-line capture options used for local app testing are available in Debug builds. Keep JSONL recordings, ROS logs, device exports, and signing files out of publication bundles.

The default live mode resumes from valid tracking. For a manual-rearm session, start with `K1_FOLLOW_MODE=manual bash tools/k1_motion.sh live` and use `bash tools/k1_motion.sh rearm`. Generate a run report with `bash tools/k1_motion.sh report "$run" --offset 5 --steady-seconds 60`.

## Regenerate the synthetic clips

Use Python 3.12, the packages in `requirements-replay.txt`, FFmpeg with libx264, and a working EGL software renderer on Ubuntu. The Python and encoder environments below are independent of the ROS image:

```bash
python3.12 -m venv .venv
.venv/bin/pip install -r requirements-replay.txt
export PYTHONPATH=. MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1
model=artifacts/ai_sapiens/ai_sapiens_description/mujoco/k1_rev2/k1.xml
demo=$(mktemp -d artifacts/k1-demo-XXXXXXXX)
.venv/bin/python tests/generate_arm_recording.py "$demo/recording.jsonl" --model "$model"
bash tools/k1_motion.sh replay "$demo" "$demo/replay.jsonl"
.venv/bin/python tools/render_replay.py "$model" "$demo/recording.jsonl" "$demo/replay.jsonl" \
  "$demo/left-only.mp4" --start 0.60 --end 3.65
```

For `right-only.mp4`, use 3.65 to 6.65 seconds. For `both-and-recovery.mp4`, use 6.65 to 9.00 seconds. The renderer checks sequence correspondence and joint limits, and visualizes `actuated_joint_rad`. Encoder outputs can differ across platforms.

The figure generator uses ReportLab and Liberation Sans. Run `python tools/draw_architecture.py --font-dir /path/to/liberation` with `LiberationSans-Regular.ttf` and `LiberationSans-Bold.ttf` in that directory.
