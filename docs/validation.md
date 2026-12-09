# Validation

The public examples exercise a fixed-base K1 arm controller. The UDP smoke feeds synthetic joint packets to the actual ROS 2 Jazzy/Zenoh bridge in an isolated Ubuntu container.

| Path | Counted unit | Result |
|---|---|---|
| Ubuntu synthetic UDP smoke | Same-stamp ROS publishes and simulator applications in a fixed 60-second window | 1,800/1,800 at 30.0 Hz in the initial verification and the paired-repository rerun |
| Ubuntu full synthetic smoke | Same-stamp applications across tracking loss, timeout and session change | 1,975/1,975, with zero unmatched, non-finite updates, joint-limit hits or applications while a gate was closed |
| Ubuntu offline smoke snapshot | Replay frames in continuous mode | 2,031/2,073 accepted, with zero joint-limit violations |
| Ubuntu ROS replay of the same snapshot | Same-stamp publishes and applications | 2,029/2,029, with zero unmatched |
| Ubuntu demo fixture replay | Same-stamp publishes and applications from the short synthetic fixture | 430/430, with no new application during the tracking gap |

The first fresh Ubuntu clone’s fixed-window receipt-to-application p95 was 8.35 ms. The earlier staged run measured 10.09 ms in the same-sized window. The paired-repository rerun measured 12.20 ms and passed the 28-test unit suite. These times begin at Ubuntu pose receipt. They exclude iPad capture, cross-device transit before receipt, and display. Pose validity, simulator application and media reproduction are measured separately.

The earlier Mac validation included an unsigned Xcode device-SDK build and a Swift depth-recovery check.

[Detailed results and test boundaries](verification.md) · [Reproduce on Ubuntu](runbook.md) · [Improvement guide](improvement.md)

## Native anchor replacement

A loopback UDP fixture used one native sender UUID with two body-anchor UUIDs. It preserved an ordinary right-only interval across an epoch change, then delivered a new anchor with its left shoulder hidden and a 90°-rotated basis. The final frames exposed both shoulders. Duplicate and reversed source sequences were sent after recovery.

| Boundary | Previous continuous behavior | Updated continuous behavior |
|---|---|---|
| Same anchor, new epoch, right arm visible | 12 right-only applications | 12 right-only applications. The left target stays fixed. |
| New anchor, left shoulder hidden | 12 wrong-basis applications. Right wrist target shifted 13.5 cm. | 0 publications and 0 applications. The gate reports `anchor_changed`, and both stored targets are held. |
| New anchor, both shoulders visible | 12 applications using the old basis | 12 applications after recalibration. The restored wrist targets equal the original neutral targets. |

The ROS comparison matched 48/48 published updates on the previous build and 36/36 after the fix, with no unmatched, non-finite, or joint-limit violations. Native recording rejected both delayed source counters. Offline replay of the new recording kept `armed=false` and held both targets through all 12 incomplete replacement frames. The desktop panel considers a post-close application current only after a fresh publication stamp has been applied. This run used synthetic joints and an isolated ROS/MuJoCo container.

The full Ubuntu unit suite passed 29/29. The independent smoke run matched 1,800/1,800 updates in the fixed 60-second window, with 12.84 ms host receipt-to-application p95. Offline replay of its fresh snapshot accepted 2,031/2,073 frames, and ROS replay matched 2,029/2,029 publications. Both had zero joint-limit violations. The panel's status rule was checked with delayed pre-close and fresh post-close application stamps.
