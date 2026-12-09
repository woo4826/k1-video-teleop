# System Architecture

![The iPad's UDP pose stream feeds same-stamp ROS batches, bounded IK and measured K1 joint state. The separate TCP branch serves the display.](video-to-motion.svg)

**Figure 1. Camera-conditioned arm control for K1 Rev.2.** (a) The iPad sends tracked arm joints to the Ubuntu receiver. ROS 2 publishes each valid arm using a common host stamp. (b) The retargeter solves bounded IK for the simulated arm actuators. The blue trace path records simulated state for verification and for the read-only display. JPEG preview travels on a separate TCP branch. The K1 inset is a crop of the [right-arm synthetic replay](../examples/right-only.mp4) at 1.40 seconds.

[Open SVG](video-to-motion.svg) · [Print PDF](architecture.pdf) · [Offline viewer](architecture.html) · [Recorded demos](../examples/index.html)

| Stage | What moves between stages |
| --- | --- |
| iPad capture | Full-body mode takes ARKit 3D skeleton joints from the same AR frame. Upper-body mode combines Vision’s 2D shoulder, elbow and wrist observations with ARKit LiDAR scene depth. Short depth recovery requires a current 2D joint and recent measured segment geometry. |
| Native Ubuntu receiver | UDP 8210 accepts bounded JSON v1 datagrams (up to 1,200 bytes). A packet carries session, frame sequence, capture time in seconds, tracking epoch and up to six tracked world-space joints. Missing joints remain missing. |
| ROS 2 | The adapter calibrates to `base_link`, with +X forward, +Y left, +Z up. For each valid arm it publishes three `geometry_msgs/msg/PoseStamped` messages with a shared ROS publication stamp. The original iPad capture time stays in the pose record. QoS is best effort, volatile and keep-last depth one. |
| K1 retargeting | The consumer matches shoulder, elbow and wrist by stamp, aligns upper-arm and forearm directions to K1 link lengths, and solves bounded IK for the Rev.2 joints. Age and per-arm validity protect the input. |
| Fixed-base MuJoCo | The arm actuators follow the IK targets. Logs preserve applied targets and realized joints separately. Missing inputs keep the previously applied arm targets. Continuous mode can update a valid arm independently and resume after tracking returns. A native anchor UUID change discards calibration and waits for both shoulders before publishing in the new basis. An epoch change with the same anchor can continue updating the visible arm. |
| Optional display | TCP 8211 carries length-prefixed JPEG frames to the panel. The panel uses the latest preview and reads the saved simulator state for display. JPEGs do not drive ROS targets and the panel does not save them. |

The filenames in a run directory follow the stages. `recording.jsonl` preserves capture and host receipt clocks, `publish.jsonl` records pose batch stamps, and `sim.jsonl` holds applied targets, measured joints and timing. `replay` bypasses UDP and ROS for deterministic control diagnosis. `replay-ros` bypasses live UDP but runs ROS and the fixed-base simulator.

## Scope

Conduit IMU and optional LiDAR point-cloud transport are a separate ROS sensor check in `compose.yaml` and `tools/check_ipad_topics.py`. A monocular RGB browser, USB camera, or file requires its own pose estimator, coordinate calibration, timestamps, and missing-joint validation. This repository’s primary pipeline starts with the iPad joint packet. The model and launcher target fixed-base simulation.

[Apple ARKit body-motion sample](https://developer.apple.com/documentation/arkit/capturing-body-motion-in-3d) · [Apple Vision body-pose observations](https://developer.apple.com/documentation/vision/detecting-human-body-poses-in-images) · [ROS REP-103](https://www.ros.org/reps/rep-0103.html) · [MuJoCo 3.5.0](https://github.com/google-deepmind/mujoco/releases/tag/3.5.0)
