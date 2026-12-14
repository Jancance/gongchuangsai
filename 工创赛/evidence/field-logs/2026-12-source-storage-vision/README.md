# 2026-12 原料区/暂存区视觉相关板端日志

这是 F407 侧的只读 SWD 运行快照，不包含 Orange Pi 视觉进程日志、相机帧或应用层串口原文。`fault=8`/序号字段仅按固件状态记录，不据此断言视觉算法本身未识别；详细原因仍待两端时钟同步与原始视觉日志。

## 文件与证据

| 文件（本目录内） | 日期 | Flash SHA-256 前缀 | 按键后结果 | 相关字段 | 解释边界 |
|---|---|---|---|---|---|
| `run-20261214-204034-146799.jsonl` (25,521,862 B; SHA256 `4bc86160d71612c315b3d0e44cba70a5f1f2cc12e2d493561b7ee012aa3e64b7`) | 2026-12-14 20:40 | `d6e216237deb70351a5243b853878b4f60dfeaec570318336fcb3c82dbaa41df` (309972 B) | monitor timeout; legs=7, phase=12, zone2 fault=0 | `s_station_sample`: tick=701102, ticket=5, `vision_ms=700992`, yaw error=2143 centideg; source cycle state=8/fault=0/rx=199 | 末段工位等待快照中存在最近的视觉观测时间及约21.43°航向误差；这不是“完全收不到视觉”的证据，也未确认ticket 5与暂存工位映射。用于对照未闭环的末段停留。 |
| `run-20261213-150826-310867.jsonl` (2,704,495 B; SHA256 `2a11a2b9ce801981fc3186473fe979243198f8606e9baa68dc60abab3c850329`) | 2026-12-13 15:08 | `a96833fb08bbbd5bc6f11b16a0eb7140d485526d66624cb72c3c4799596a8be2` (292276 B) | fault, +98607 ms, legs=3, fault=6 | low=0; source_cycle=0; item=3; rx=154; parallel=4/2; path_error=0 | 腿3后ZONE2 fault6；低层原料状态无fault8，source-parallel cause=2。保留为原料阶段失败线索，不定性为视觉故障。 |
| `run-20261213-152243-690863.jsonl` (8,469 B; SHA256 `4fe78bf6dfcab9c732f0ec56044a83cfa99a4cfbfcfb6428e6b39b4041106fb0`) | 2026-12-13 15:22 snapshot | `162cddb0e1b2d295edaf866fd9d8041e29431fa352e36b7677c34a6f900b84bf` (290736 B) | snapshot (RAM: legs=2, fault=8), N/A | low=8; source_cycle=8; item=0; rx=23; parallel=4/7; path_error=0 | 独立单次快照：腿2、ZONE2/低层fault8，source-cycle fault8、source RX计数23。不是完整趟次日志。 |
| `run-20261213-153355-069470.jsonl` (1,868,026 B; SHA256 `0b7f716a02d87b2e30d5581ebf01154ad976b060a36338fec611832f47aa46b4`) | 2026-12-13 15:33 | `162cddb0e1b2d295edaf866fd9d8041e29431fa352e36b7677c34a6f900b84bf` (290736 B) | fault, +25703 ms, legs=2, fault=8 | low=8; source_cycle=8; item=0; rx=77; parallel=4/7; path_error=0 | 完整故障趟：腿2、ZONE2/低层/source-cycle fault8，source item=0、RX计数77。 |
| `run-20261214-152144-343945.jsonl` (7,135,940 B; SHA256 `3443513faed4c3a127df4dad545c38894c04e22326a81d60e7fd1f104b929cdb`) | 2026-12-14 15:21 | `e026d1a607d7210b690bd3a23901167c7aeb5f3f8b621f71082da27cdef94cb5` (309972 B) | fault, +155724 ms, legs=5, fault=8 | low=8; source_cycle=8; item=2; rx=147; parallel=4/7; path_error=0 | 完整故障趟：腿5（进入第二批原料流程后），ZONE2/低层/source-cycle fault8，source item=2、RX计数147；后续导航取消。 |

## 软件构建

- 从已整合的发布候选源码隔离构建 Keil `Vehicle_Integrated`：0错误、0警告（Code=292224）。`Vehicle_Offline`：0错误、0警告（Code=115280）。AXF更新为本次构建产物；本机原构建日志位于工作区临时目录，不混入现场JSONL。
- 该构建只证明软件可链接，不代表下载、板载运行或视觉收帧问题已经实测解决。

## 共同限制与待补证

- 日志头均标记 `target_writes=false`；它们是运行时RAM只读取证，不是下载、烧录或视觉端日志。
- `rx`是固件内部接收计数，不能单独等同于相机识别成功/失败；同理，视觉端没有发出可见结果也可能是曝光、串口、票据/时效、握手或应用层筛选。
- 要闭环需在同一趟保存 Orange Pi 视觉原始帧/协议收发及时间戳，并与这里的ticket、run、pose、sequence、rx、首故障字段对齐。
- 不相关的导航几何故障、成功趟、HWT诊断和视频未混入本证据包；仅附一趟末段无故障超时作为状态对照，已明确标记非视觉丢失证据。
