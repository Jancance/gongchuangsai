# D=0 时 P 首阶段扫描

MATLAB 9.8.0.1323502 (R2020a)。90° profile reference duration = 0.74702 s，目标为 0.75 s。

| P | D | 工况 | 完成 | 中位 START→到达 (s) | 成功工况最慢 START→终态 (s) | 最大超调 (°) | 全工况满足0.75s |
|---:|---:|---:|---:|---:|---:|---:|:---:|
| 2.0 | 0.0 | 6 | 2 | 2.040 | 2.730 | 2.276 | false |
| 2.5 | 0.0 | 6 | 2 | 1.870 | 2.790 | 2.276 | false |
| 3.0 | 0.0 | 6 | 2 | 1.790 | 2.800 | 2.276 | false |

All direction/plant cases are retained in `cases.csv`. `summary.csv` and `result.json` contain the same aggregate and full machine-readable evidence.

The user target is a completed 90-degree rotation within 0.75 s. The profile reference duration is not completion evidence. `start_to_arrival_s` is the modeled first time after the reference profile when angle error is <=0.8 degrees and sensed rate is <=1 degree/s. `start_to_stopped_s` is the modeled software terminal after that condition remains true for 0.7 s. The target is assessed against software terminal time. No limits or assumptions were relaxed.
In this scan, the 0.75 s target is mathematically unattainable under the retained 0.7 s dwell after the 0.74702 s reference profile. First arrival itself also exceeds 0.75 s in every completed case.

D=0 is a proposed candidate only. Current `TurnBrake_Init` clamps `tail_kd < 100U` to 300U, so current product code does not permit D=0.

Plant values are assumptions carried over from the envelope sweep. They are not measured vehicle dynamics. The result does not establish physical rotation time, safety, or field success.

需求核对：R `RUN-01/04/07`、`FIELD-06`、`PWR-01`；工程选择 E `MOT-02`、`RUN-06`；官方答疑 Q `FIELD-05`、`OBS-03`、`QR-04` 仍待确认。此次仅为 MATLAB 模型前置分析，不构成下载、实车或比赛验收证据。
