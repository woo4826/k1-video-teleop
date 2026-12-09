# K1 Video Teleop

Follow a person’s arms with a simulated ROBOTIS K1 Rev.2. An iPad tracks the arm joints, and an Ubuntu ROS 2 bridge retargets the motion in fixed-base MuJoCo.

[Demo](#demo) · [Architecture](#architecture) · [Quick start](#quick-start) · [Verification](#verification)

## Demo

**Real iPad capture.** The left pane shows a recorded arm movement with the tracked joints overlaid. The right pane shows the simulated K1 during that capture. The clip has facial pixelation and no audio.

https://github.com/user-attachments/assets/579027e4-ef03-4b65-9259-2199704fe49a

[Download the iPad demo MP4](https://raw.githubusercontent.com/woo4826/k1-video-teleop/main/examples/ipad-capture/arm-tracking-demo.mp4)

### Synthetic replay examples

These clips cover one arm at a time and what happens when tracking drops out.

| Scenario | What to watch for | Video |
| --- | --- | --- |
| Left arm only | The left arm follows while the right arm holds | [Left-arm replay](examples/left-only.mp4) |
| Right arm only | The right arm follows while the left arm holds | [Right-arm replay](examples/right-only.mp4) |
| Two arms, tracking loss, recovery | Both arms hold their last targets through the gap and resume on valid input | [Tracking recovery replay](examples/both-and-recovery.mp4) |

[Offline viewer for the synthetic examples](examples/index.html)

## Architecture

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/architecture-dark.svg">
  <img src="docs/architecture-light.svg" alt="iPad joints travel over UDP to Ubuntu, through same-stamp ROS 2 pose batches, and into bounded IK for fixed-base K1 MuJoCo. A separate TCP branch carries JPEGs to the preview panel.">
</picture>

1. **Capture.** The iPad records shoulders, elbows, and wrists with ARKit or Vision with LiDAR depth, then sends joint packets to Ubuntu.
2. **Retarget.** The ROS 2 adapter labels each arm's three joints with the same stamp. The controller uses upper-arm and forearm directions to solve bounded K1 joint targets.
3. **Hold and recover.** An arm holds its last target while its joints are missing. If the tracking anchor changes, the adapter waits for both shoulders to recalibrate.

The optional JPEG preview runs on a separate TCP path. [Full architecture](docs/architecture.md) · [Printable diagram](docs/architecture.pdf)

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

## Verification

The isolated Ubuntu smoke matched **1,800/1,800** updates in a 60-second window on the UDP → ROS 2 → MuJoCo path. The full smoke reported zero unmatched applications, joint-limit violations or applications during closed gates. It does not measure camera-to-display latency. [Validation and failure cases](docs/validation.md)

## Developer notes

```text
ios/                 Swift capture app and network packet definitions
k1_teleop/           UDP receiver, ROS 2 bridge, IK and MuJoCo execution
tools/               Launch, snapshot, replay and render
examples/            Pixelated iPad demo and synthetic regression media
docs/                Architecture, usage and evaluation
```

[Improvement guide](docs/improvement.md) · [Third-party notices](THIRD_PARTY.md)
