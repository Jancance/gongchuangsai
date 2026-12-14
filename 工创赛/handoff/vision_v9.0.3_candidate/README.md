# V9.0.3 visual-alignment recovery candidate

Scope: local candidate only. No Orange Pi deployment, service restart, STM32 download/reset, UART write, or vehicle movement was performed. Baselines: V9.0.2 `pi/align9.py`, V5.14.3 `station_metric_window.py`, and V9.0.2 `source_fast_cycle_view_20261115.py`.

## Fixes

- On a >30 mm metric discontinuity, reject that frame and clear both the pending window and stale `last_accepted` anchor. Then require the existing three new, fresh, mutually stable observations before metric readiness returns. This breaks the permanent reason-7 loop without removing the discontinuity guard.
- V9 converts center residuals through the calibrated image-plane matrix and evaluates XY in millimetres. It corrects XY first until norm <=5 mm, then enables yaw correction. To remain compatible with V9.0.2 `v9_speed.inc`, terminal lock additionally retains its <=2 px per-axis envelope; the pixel residual is also corrected while the calibrated XY norm is within 5 mm.
- Yaw controller uses 1.5 deg normal entry and 1.0 deg exit. If the initial error falls in the 1.0..1.5 deg hysteresis band, three fresh complete observations trigger a bounded re-entry so the stricter final <=1.0 deg gate cannot deadlock.
- Lock now requires complete geometry, XY <=5 mm, per-axis pixel residual <=2 px (V9.0.2 wire-acceptance compatibility), yaw <=1.0 deg, and three consecutive fresh observations. Any failed frame resets the final count.
- Capture logging no longer overwrites `metric_candidate_valid` with boolean(V9 status 2); it records `v9_locked` and `v9_observation_valid` separately.

## Requirements checked

- E: VIS-04, VIS-07, VIS-12, VIS-15, RUN-06. These govern functional-area fine positioning, complete ring geometry, freshness/stability, consecutive observation gating, and non-stalling state transitions. No formal R rule was changed.

## Validation

- MATLAB pre-implementation simulation passed for stale-anchor re-acquisition, XY-first control, yaw hysteresis, and 3-frame final locking.
- Python tests exercise reason-7 recovery, full-geometry enforcement, calibrated mm threshold, XY-before-yaw, hysteresis/deadband recovery, and three-frame lock.
- These are software/model checks only; physical centering, camera-to-body calibration, Pi runtime version, and vehicle acceptance remain unverified.
