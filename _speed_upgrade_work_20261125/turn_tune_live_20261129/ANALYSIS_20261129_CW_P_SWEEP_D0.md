# CW90 P-first tuning at D=0

Date: 2026-11-29 (Asia/Shanghai)

Candidate: `TURN90PD2`, CW90 PLAN21, Integrated isolated tuning target. Seven valid single runs completed with terminal STOP mask 15, four reported wheel RPM values at zero, trip=0, and subsequent REARM acknowledged. These are firmware telemetry results; physical stop and floor angle were not independently measured.

The timing definition is yaw change >=0.5 degrees from the first active sample to the first sample with absolute angle error <=1 degree and absolute yaw rate <=3 degrees/s. Three-sample stability and software terminal times are reported separately. This matches the agreed field metric; it does not treat ARM-to-motion delay as part of the 0.75 s interval.

| Run | P | D | Motion onset after START (ms) | Onset to target (ms) | Onset to 3-sample stable (ms) | Onset to software terminal (ms) | Peak abs rate (deg/s) | Final error (mdeg) | Result |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 02 | 2.000 | 0.000 | 1912 | 1902 | 2102 | 4317 | 211.608 | -115 | Complete |
| 04 | 2.250 | 0.000 | 1912 | 1704 | 1905 | 4010 | 214.721 | -137 | Complete |
| 05 | 2.500 | 0.000 | 1912 | 1607 | 1808 | 3708 | 221.984 | -87 | Complete |
| 07 | 2.750 | 0.000 | 1911 | 1501 | 1703 | 4007 | 212.646 | -54 | Complete |
| 08 | 3.000 | 0.000 | 1914 | 1703 | 1903 | 4025 | 219.848 | -60 | Complete |
| 09 | 2.750 | 0.100 | 1911 | 1805 | 2005 | 4009 | 217.590 | -153 | Complete |
| 10 | 2.750 | 0.200 | 1911 | 1903 | 2103 | 4007 | 212.768 | -181 | Complete |

Within these CW runs, P=2.750/D=0 was the fastest observed candidate. Raising P from 2.750 to 3.000 made arrival slower; increasing D from 0 to 0.100 and 0.200 at fixed P=2.750 also made arrival slower and final error larger. This is a one-run-per-setting comparison, not a global optimum or repeatability claim. No tested setting met 750 ms. The roughly 1.91 s START-to-detectable-motion delay also remained nearly constant, suggesting that P/D changes alone do not address all of the elapsed time.

Aborted/failed runs are retained but excluded from parameter comparison:

- Run 01, P=2.000/D=0.000: firmware stopped before the motion backend began; TMQ showed `trip=5`, `safety_fault=32`, `can_guard_cause=2`, and `can_guard_bad_nodes=15`. HWT stayed fresh and wheel RPM remained zero. This points to the CAN feedback readiness guard, not HWT staleness.
- Run 03, P=2.250/D=0.000: host detected a TMQ sequence/tick reset immediately after START and sent STOP. A later passive capture showed the board back at idle with VM off and wheel RPM zero. It was not a valid parameter result.
- First Run 06, P=2.750/D=0.000: START was accepted, then the serial stream timed out; no reliable run or stop confirmation was captured. A later passive capture showed a booted idle stream. The user reset the controller and authorized a retry.
- Retry Run 07 at P=2.750/D=0.000 completed with fresh telemetry and terminal evidence.

The 0.75 s goal remains unmet. Under this CW test profile, the measured 1.50 s best arrival is still twice the target; software terminal takes about 4.0 s from first detected motion. Do not label the candidate accepted or stop tuning on the basis of these data. Any further P/D work should first decide whether to test CCW symmetry; changes to the reference profile would be a separate control factor and require a fresh MATLAB R2020a precheck before implementation under the project rule.

Raw TX/RX and parsed event logs are stored under `run_01` through `run_10`. Passive preflight and post-fault captures are stored alongside their run directories. Run 01 and 03/06/first attempt are retained as fault evidence.

Requirements checked: R `RUN-01/04/07`, `FIELD-06`, `PWR-01`; engineering choices E `MOT-02`, `RUN-06`; official Q `FIELD-05`, `OBS-03`, `QR-04` remain pending technical clarification. No firmware was downloaded during these runs. The isolated candidate was already present on the board per the user's confirmation.
