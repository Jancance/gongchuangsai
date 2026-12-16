## 2026-12-16 V11.1.14 升降初始回零 phase 28 顶部确认放行（E）

基于 V11.1.13。V11.1.13 到原料站前提前准备时 Z 升降控制器 phase 28 读取 0x3A 得到 `flags=0x01`（使能=1、到位=0、无堵转/保护），原代码单帧判 `LRC_CAUSE_DRIVER(9)`，随后 `startup_axes_cause=11`、区域健康 `mask=0x300`，在距原料站 330.3 mm 处因 HEALTH 停车。保留数据 `home_flags=3`、`home_exit_confirmed=1`、`position_after_raw=-67`、`speed_raw=39`、`top_valid=0`。

修改仅 `CHASSIS/USER/lift_ruler_calibration.c` phase 28：初始回零 `operation==0` 时不再要求 0x3A 到位位本次已经置 1，但保留通信/回零失败/超时和堵转保护位 `0x0C` 硬失败，并要求使能位或到位位至少一个为 1；后续仍用 phase 29 新鲜零速、phase 30 退出位置容差、phase 31 编码器和原有顶部发布流程确认顶部参考。非初始回零仍保留原位位要求。没有跳过回零，也没有在未确认位置时下发下降。

验证与产物：MATLAB `validation/preflight_lift_home_exit.m` 通过（796 项逻辑检查）；Keil 双目标均 0 错误 0 警告（见 `build-Vehicle_*.log`）。`Vehicle_Integrated-v11.1.14.bin` 323396 字节 SHA256 `a5899fa0e27cd376bdb4f3c887761dcf5c19a0c4ee305470b14316f797336d81`；`Vehicle_Offline-v11.1.14.bin` 138932 字节 SHA256 `90b7c6177f7d6e5041dc4835bfc658aa5ff99f5a33153a976973fb10b4f7826d`；BIN 与对应 AXF 的 PT_LOAD 加载镜像一致。Offline BIN 与 V11.1.13 相同。根目录 `Objects` 的 AXF 已更新，完整清单见 `SHA256.txt`。

继承 V11.1.13 的 `can_guard_ready` 500 ms 宽限、V11.1.12 HWT101 0x48 校准、冷上电/热复位逻辑、V11.1.9 视觉超时 `heading_ready` 重算；配套 Pi 沿用 V11.1.6。

**未烧录、未实车验证、未推送 GitHub**。烧录后需用单趟验证初始升降回零及后续原料取放；堵转/保护、位置超差、通信失败仍按原保护停车。

同一板最新一轮还出现独立故障：原料站取第 1 件时 `g_source_parallel_poll_first` 为 `SPF_LIFT`/node 5/`SPF_POLL_POSITION_WINDOW(7)`，`current=4531.1`、`goal=4017.13`；随后 DM 0x4310 `state=8/result=2`，启动组 cause=7，联动 source/low/it/zone station fault=8。该问题未包含在本版本修复中，待单独分析。

已核 R `RUN-01/04/07`、`PWR-01`；E `RUN-06`、`CAL-05/MECH-06`；Q `OBS-03`、`QR-04` 等既定待答疑项不变。
