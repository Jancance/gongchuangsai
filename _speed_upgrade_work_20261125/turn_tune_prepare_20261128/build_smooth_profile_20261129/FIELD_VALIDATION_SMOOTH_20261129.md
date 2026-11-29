# 顺时针 90° 平顺候选交付

2026-11-29（北京时间）。当前目标是车体转动平顺、起步响应快、到位准。最高速度可让步，0.75 秒已从本轮验收条件移除。先做同工况单趟对照。

## 候选与软件验证

- 隔离工程入口为 `3.stm32f407工程/gongxun-f407.uvprojx`，下载目标为 `Vehicle_Integrated`。该目标的配置仍是旋转调试 Field3。与 `../build_candidate_keydiag_20261129/3.stm32f407工程/` 对照的 2011 个源文件、库和工程配置项目仅 `CHASSIS/USER/turn_brake.h` 有差异。该文件保留 CRLF，改动仅为 `{190.0f,1000.0f,12000.0f}` → `{190.0f,700.0f,7000.0f}`。
- MATLAB R2020a 按固件七段参考方程计算，90° 理想参考时长由 0.7470 s 变为 0.8451 s，峰值加速度由 1000 降至 700 °/s²，jerk 由 12000 降至 7000 °/s³，参考峰速 190 °/s。证据 `../../heading_turn_analysis_20261128/smooth_profile_precheck_20261129/summary.csv`。轮端、车体和停车动力学待现场验证。前一次带假设轮端的模型全部越界停机，用作模型失配证据。
- Keil 全量重建 Integrated 0 错 4 警告、Offline 0 错 3 警告，来自 `lift_ruler_adapter.c` 和 `source_prepare.inc` 的已有不可达代码。Integrated 的 `heading_session.o` 包含新加速度及 jerk 常量。

| 目标 | AXF 字节数 | AXF SHA-256 |
|---|---:|---|
| Vehicle_Integrated | 1571020 | `77b31e9058b184469c5dae3c34f84faf6adde10797e72cc2f384bae7752c694c` |
| Vehicle_Offline | 1510780 | `472939c1af60005bce6d12df23b5e61146324a0c0c985f39b32e43d7226f586e` |

新旧固件都会上报 `TURN90PD2`，TQ1 可以核对调试配置和 P/D。区分曲线版本可核对 Keil 下载目标及 AXF，或回读 Flash 与 ELF 加载段比对。Integrated 加载段 `0x08000000` 起 132920 字节，新候选 SHA-256 为 `d347d117c3646654653c4c978d1d212540733a87182043cd1c69a47cbdda753d`，当前本地旧候选同段为 `b66eb6f21c63e52efecda5b233d35f54556b0a256b3efad6f996c3b57e628f15`。这是本地镜像数据，板上版本待确认。

## 同工况对照

旧版参考见 `../../turn_tune_live_20261129/run_07_result.json` 和同目录第 07 趟原始记录。顺时针 PLAN21、P=2.750、D=0 的 HWT 首次到位比明显偏转晚 1.501 s，三帧稳定晚 1.703 s，软件终态晚 4.007 s，终态航向误差 −0.054°。七次有效日志的 `motion_start_delay_ms` 为 1911–1914 ms，以设备首个活动序列样本为起点。另按 `events.jsonl` 的主机单调时钟计算，从 `tx_written START` 到主机收到明显偏转帧为 2.015–2.047 s，第 07 趟为 2.047 s，包含串口及主机接收延迟。

第 07 趟同一设备时钟下，首活动帧的 VM 和 PE2 已置位，约 1.110 s 后运动后端进入活动，约 1.711 s 后首个非零旋转修正出现在 TMQ，约 1.911 s 后 HWT 首次观测到至少 0.5° 偏转。`App_HeadingPowerReady` 明确等待 PE2 后 1000 ms，并要求四轮都有等待结束后的新鲜 CAN 反馈。这些是报文首次观测时间，TMQ 约 100 ms 一帧。参考曲线变化作用在开始出力后，启动准备要另用日志诊断。

现场使用相同地面、载物、起点和朝向。下载并核实 Integrated 镜像后，确认车体停稳、旋转空间及断电条件。先确认当前串口身份和新鲜待机状态，再用既有无线工具设定并锁存 CW、PLAN21、P=2.750、D=0，仅测试一趟。以下 dry-run 已核对参数选择且未打开串口。

```powershell
python 工创赛/scripts/p1_turn_pd_tune_dryrun.py --direction cw --tune-axis d --fixed-p 2750 --start-index 0 --max-candidates 1
```

固定机位记录起步、转动中段和收尾是否顿挫，地面标记记录终态朝向与中心漂移。日志对照启动至明显偏转、四轮速度建立、转动至首次到位（误差≤1°且角速度≤3°/s）、三帧稳定及终态误差。记录板端停车结果、四轮 STOP 和反馈零速，同时现场确认车体停稳。车体的平顺、起步和到位均待实车对照，故障时保留首故障并停止本次试验。此候选尚未下载或发车。

规则 R 已核 `RUN-01/04/07`、`FIELD-06`、`PWR-01`，工程 E 对应 `MOT-02/04`、`RUN-06`，Q `FIELD-05`、`OBS-03`、`QR-04` 待技术答疑确认。
