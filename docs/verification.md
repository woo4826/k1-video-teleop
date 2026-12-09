# Verification

See the [runbook](runbook.md) for the commands and artifact layout. These results cover synthetic Ubuntu runs and earlier Mac build checks.

## Ubuntu candidate · Linux amd64

ROS 2 Jazzy, `rmw_zenoh_cpp` 0.2.13, MuJoCo 3.5.0. The active K1 XML SHA-256 is `2baf63f7bf113b09719707e5e22ccb125a3cd272758e256524d535a2a0133462` from [the verified model manifest](k1-rev2.sha256). The ROS smoke and replay used separate network-none containers with the generated input on loopback. The unit suite passed 28 of 28.

| Check | Observed result |
| --- | --- |
| Steady synthetic UDP to ROS to MuJoCo | 1,800 matched updates in 60 s (30.0 Hz). Ubuntu receipt-to-application p50 7.88 ms and p95 10.09 ms. |
| Whole synthetic smoke | 1,975 publications and 1,975 same-stamp applications. Zero unmatched applications, joint-limit hits, non-finite updates, or new updates while input was closed. Worst observed input timeout 243.35 ms. |
| Independent left and right actuation | Realized wrist excursion was about 83.76 mm on each requested side. Opposite-side excursion was at most 0.016 mm. Wrist target error at the isolated checks was about 2.86 mm. |
| Smoke snapshot and offline replay | All three source traces copied byte for byte after the smoke run. The offline replay accepted 2,031 of 2,073 frames in continuous mode with zero joint-limit violations. |
| Same smoke snapshot over ROS | 2,029 of 2,029 publications matched, with zero unmatched and no new applications during closed gates. Host p95 was 10.34 ms. |
| Published synthetic example fixture | Offline replay accepted 430 of 450 frames. Its separate ROS replay matched 430 of 430 publications, with zero unmatched, zero new applications during the tracking gap, and p95 12.38 ms. Ubuntu rendered and decoded all three clips from its actuated states. |

The smoke uses manual rearm for explicit gate checks. Offline replay and the standalone ROS replay use continuous mode by default. Their acceptance counts can therefore differ. The timing numbers start at Ubuntu pose receipt. They do not include iPad capture or preview display latency.

## Prior evidence

- The Mac handoff records an unsigned Xcode 26.6 device SDK build and a Swift depth-recovery test. Its Linux arm64 smoke matched 1,800 updates in 60 seconds with p95 13.65 ms. Device SDK compilation was not repeated on Ubuntu.
- Physical capture, current camera-to-display latency, and robot hardware were outside this candidate verification. No camera or physical controller was opened.

## Repeatable improvement

1. Freeze a short recording and the exact model, image, schema, and time window. The same input and labels belong in both baseline and candidate runs.
2. Inspect the first stage that diverges. In the capture file compare timestamps, missing joints and visible arms. In the ROS trace check complete per-arm messages and one stamp per batch. At IK compare target position, clipping and joint range. At actuation compare the commanded and realized positions. Exclude preview decoding from timing the pose path.
3. Change one component and run the same snapshot with `replay` and `replay-ros`. Re-run the native UDP smoke to catch integration regressions. Preserve the original measurements and record progress against the same validity and physical criteria.
4. Report per-arm coverage, isolated and simultaneous arm motion, hold/recovery, dropped or duplicate stamps, wrist error, p50/p95, limits and non-finite values. For a new capture set, record the source and terms. Keep people, viewpoints and derivatives disjoint between development and independent evaluation.
