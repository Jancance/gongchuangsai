# 2026-12-14 V9.0.2 visual lock diagnosis and V9.0.3 candidate

## Evidence

- `run-20261214-071219-872001.jsonl`: read-only STM32 CMSIS-DAP trace. Flash matched the 309,576-byte V9.0.2 integrated BIN. The 900-second watch timed out; mission remained at 4/8 and Stage3 state 2 / phase 6 / item 0, with no latched stage3 fault. O91 observations remained `valid=2`, `lock=0`.
- `orange-pi-observation-extract.txt`: user-provided Orange Pi output. Last captured station-window records show `metric_reason=7`, `samples=0`, V9 `reason=approach`, `status=2`, zero motion command, and sub-pixel residuals. This points to stale metric jump-anchor lockout while preserving uncertainty about complete runtime provenance.

## Candidate fix

See `../../../../handoff/vision_v9.0.3_candidate/README.md`. It rearms the >30 mm stale anchor after rejecting the jump frame, retains three fresh stable metric observations, uses XY-first 5 mm control and 1.5/1.0 degree yaw hysteresis, and requires three final full/fresh frames. It preserves V9.0.2 firmware's <=2 px per-axis lock wire guard.

## Validation boundary

MATLAB policy preflight and nine Python tests passed. These are software/model checks only. No STM32 flash/reset, Pi service restart, or physical vehicle acceptance is represented by this report.
