# K1 Video Teleop

Follow a person’s arms with a simulated ROBOTIS K1 Rev.2. An iPad tracks the arm joints, and an Ubuntu ROS 2 bridge retargets the motion in fixed-base MuJoCo.

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="examples/poster.webp">
  <img src="examples/preview.webp" alt="A synthetic left-arm target and the simulated K1 arm following it in MuJoCo." width="700">
</picture>

**Synthetic left-arm tracking.** The fixed-base K1 follows a generated left-arm target while the right arm holds its position. [Watch demo](examples/left-only.mp4) · [System architecture](docs/architecture.md)

## Quick start

Run from the repository root. Ubuntu runs the bridge and simulator. The optional capture app builds on macOS. The model setup downloads and verifies the pinned ROBOTIS K1 assets. [K1 asset source](https://github.com/ROBOTIS-GIT/ai_sapiens/tree/30631037c58b9bfdb20044bfb5670f1c754c600e)

### Ubuntu

With Git and Docker installed:

```bash
bash tools/setup_model.sh
docker build -f Dockerfile.motion -t k1-video-teleop:local .
bash tools/k1_motion.sh smoke
```

The synthetic smoke runs in an isolated container and prints its run directory under `artifacts/`.

### macOS and iPad

Open `ios/K1ARKit.xcodeproj` in Xcode. Select the K1ARKit scheme, your signing team, and an iPad that supports the chosen capture mode. In the app, enter the Ubuntu LAN address and UDP port `8210`. [Capture and signing instructions](docs/runbook.md#ipad-capture-and-ubuntu-panel)

### Capture or replay

- Set `UBUNTU_IP` and `IPAD_IP`, then run `bash tools/k1_motion.sh live` before starting capture in the app. The optional desktop panel receives JPEG previews on TCP 8211.
- Run `bash tools/k1_motion.sh snapshot RUN_DIRECTORY`, then pass its output to `replay` for the deterministic simulator or `replay-ros` for the ROS 2 path. [Usage and output guide](docs/runbook.md)

## Recorded demos

| Scenario | Observed motion in MuJoCo | Replay media |
|---|---|---|
| Synthetic left arm only | The requested wrist moves while the opposite arm stays near its initial position | [Video](examples/left-only.mp4) |
| Synthetic right arm only | The requested wrist moves while the opposite arm stays near its initial position | [Video](examples/right-only.mp4) |
| Synthetic both arms → loss → recovery | Both arms follow the fixture, hold prior targets during the tracking gap, and resume on valid input | [Video](examples/both-and-recovery.mp4) |

[Offline demo viewer](examples/index.html)

## Verification

The isolated Ubuntu smoke matched **1,800/1,800** updates in a 60-second window on the UDP → ROS 2 → MuJoCo path. The full smoke reported zero unmatched applications, joint-limit violations or applications during closed gates. It does not measure camera-to-display latency. [Validation and failure cases](docs/validation.md)

## Developer notes

```text
ios/                 Swift capture app and network packet definitions
k1_teleop/           UDP receiver, ROS 2 bridge, IK and MuJoCo execution
tools/               Launch, snapshot, replay and render
examples/            Synthetic regression media
docs/                Architecture, usage and evaluation
```

[Architecture and figure](docs/architecture.md) · [Improvement guide](docs/improvement.md) · [Third-party notices](THIRD_PARTY.md)
