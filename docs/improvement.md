# Improvement guide

1. **Freeze the input.** Take a snapshot and record the model and image digests, schema, valid-arm definition and time window. Preserve pose records privately. For new captures, track permission, source and recording conditions. Keep people and derived clips disjoint across development and held-out sets.
2. **Find the first divergence.** In `recording.jsonl`, inspect visibility, clock progression, sequence, tracking epoch and arm coverage. In `publish.jsonl`, inspect complete per-arm batches and shared timestamps. In `sim.jsonl`, compare target and realized wrist or joint position, clamping, and when updates stop or resume. Evaluate JPEG preview independently from the pose branch.
3. **Change one boundary.** Use `replay` for IK and actuation changes, `replay-ros` for receiver-side batching and clock changes, and the synthetic UDP smoke to confirm integration. Reuse identical inputs, model and acceptance thresholds for baseline and candidate.
4. **Report the same denominators.** Measure per-arm coverage, independent and simultaneous motion, missed or duplicate stamps, loss and reacquisition, joint limits, and wrist accuracy. Host receipt-to-application latency can be compared on one clock. Measure camera-to-display latency with a shared clock or a timed recording.

[Architecture](architecture.md) · [Validation](validation.md) · [Snapshot and replay commands](runbook.md#isolated-ubuntu-verification)
