# Third-party notices

| Material | Source and handling |
| --- | --- |
| K1 Rev.2 MJCF and referenced meshes | ROBOTIS `ai_sapiens` at commit `30631037c58b9bfdb20044bfb5670f1c754c600e`. The assets stay outside Git and `tools/setup_model.sh` verifies all 163 listed files. See the [upstream Apache-2.0 text](licenses/ROBOTIS-Apache-2.0.txt) and the [official repository](https://github.com/ROBOTIS-GIT/ai_sapiens). |
| Capture API and reference | The Swift app uses the Apple SDK for ARKit and Vision. The 3D mode follows the approach in Apple’s [body-motion reference](https://developer.apple.com/documentation/arkit/capturing-body-motion-in-3d). Xcode and the Apple SDK remain separate dependencies. |
| Arm-retargeting references | The [ROBOTIS AI Worker pose publisher](https://github.com/ROBOTIS-GIT/robotis_applications/blob/7d8555c8ee7c8b93bfe32e02aca53bf34f17c54c/robotis_vuer/robotis_vuer/vr_publisher_sh5.py#L397-L456) and [Cyclo arm retargeter](https://github.com/ROBOTIS-GIT/cyclo_control/blob/878eff000662daacd9dd98d0950ee7a81e09a864/cyclo_motion_controller_ros_py/scripts/arm_retargeting.py#L145-L242) describe separating pose input from the robot retargeter and using limb directions. |
| Middleware and simulator | [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/) with [rmw_zenoh](https://github.com/ros2/rmw_zenoh) and [MuJoCo 3.5.0](https://github.com/google-deepmind/mujoco/releases/tag/3.5.0) run in the motion image. Their distribution terms remain with their upstream packages. |
| Example media | The three synthetic replays use generated joint fixtures and fixed-base simulation. The separate iPad capture uses the project author's arm-tracking recording, with facial pixelation and no audio. |

The ROBOTIS license text documents the upstream model. A repository-wide license grant for the original Swift, Python, documentation and media is pending the owner’s selection.
