## 2026-12-16 V11.1.13 扫码停车切换 can_guard_ready 瞬断宽限（E）

基于 V11.1.12。实测 20:34 趟扫码头到切 VM 相差 211 ms，切 VM 瞬间 `g_safety_fault=0`、`g_can_guard_ready` 由 1 掉 0，单帧即触发 cause 2 切 VM 锁死整趟；35.26 s 的 `0x20 CAN_DATA` 是切 VM 后轮子断电的后果。

修改仅在 `CHASSIS/USER/chassis_auto_test.c`：新增 `Auto_RunHealthyWithGuardGrace(now)`，仅替代运行监督 `Auto_CheckLocked()` 的健康判定——真实安全故障（`g_safety_fault`/`g_rtos_fault`/`g_motion_diag_fault_latched`/`g_motion_auto_stop_cut_vm`/`g_wheel_test_*`）仍立即 cause 2；仅 `g_can_guard_ready==1` 这一项改为连续掉线满 500 ms 才切 VM，恢复即清计时。会话复位清零计时；严格 `Auto_BaseHealthy()` 与其它 8 处准入调用保持不动，轮驱保护位 `0x0C`/`0x0D`、CAN 保护位 0x40、持续丢数 0x20 均不受宽限影响。

MATLAB `validation/preflight_guard_grace.m` 通过（211 ms 瞬断吸收、499/500 ms 边界、硬故障立即切、恢复重计时、tick 回绕、严格准入不放宽）；C 等价离线交叉检查一致。继承 V11.1.12 HWT101 官方 0x48 校准、冷上电标定/热复位复用、V11.1.9 原料区 `heading_ready` 重算；Pi 沿用 V11.1.6。

构建与产物：待 Keil GUI 关闭后重跑双目标，SHA256 以最终 `SHA256.txt` 为准。未烧录、未实车验证、未推送 GitHub。已核 R `RUN-01`/`PWR-01`；E `FIELD-08`/`LOC-07`/`VIS-10`/`VIS-15`/`CAL-02`；Q `OBS-03`/`QR-04` 待答疑。

## V11.1.12 历史说明（按官方协议重写 0x48 校准）

基于 V11.1.11。实测发现 V11.1.11 虽然流程报 `result=1/state=8`，但静止时原始 `g_hwt_wz_dps≈9°/s`、原始 yaw 仍以约 8.8°/s 增长：只发 `48 01` 与 `48 00` 没有真正让模块校准成功。按维特 HWT101 官方协议（参考：《HWT101协议》）重写 0x48 任务校准流程：

1. `FF AA 69 88 B5`（KEY 解锁），等 200 ms
2. `FF AA 48 01 00`（自动获取零偏），等 500 ms
3. `FF AA 00 00 00`（保存）
4. 等满 20 s
5. `FF AA 27 48 00`（回读 0x48 状态），回复首字节为 0（`55 5F 00`）才判校准成功

实现：`CHASSIS/USER/hwt101.c` 新增 `Hwt_Cal48Tx/Hwt_Cal48Update/Hwt_Cal48Fail` 等，0x48 用独立子状态机按上述时序推进（不阻塞任务、不依赖轮询延时）；`g_hwt_cal_start_tx_result=1` 在 `48 01` 发送成功后置位，`g_hwt_cal_end_tx_result=1` 在回读成功时置位，`g_hwt_cal_result=1/g_hwt_cal_state=8` 仅在回读 `55 5F 00` 后成立；回读非 0（cause 13）或超时（cause 14）判失败。新增诊断量 `g_hwt_cal_status_raw`、`g_hwt_cal_reply_count`、`g_hwt_cal_status_reply[11]`。A6 静态试验、通讯/校验/安全中止条件与原有 20 s 计时、启动门禁/失败兜底保留。`hwt101.h` 注释与外部声明同步更新；文件保持 GBK 编码。

继承 V11.1.10：冷上电（POR/BOR）在蜂鸣器响前完成 0x48 + 软件零偏/漂移标定并写入 RTC 备份寄存器；热复位（复位键/PC13 长按/看门狗）跳过校准、复用备份并锁定软件标定，仅等版本查询后进入握手。继承 V11.1.9 原料区视觉超时降级 `heading_ready` 重算；其余停稳/净空/离站门禁未改。烧录工程 `handoff/firmware_v11.1.12/3.stm32f407工程/gongxun-f407.uvprojx`，实车选 Vehicle_Integrated；香橙派沿用 V11.1.6。

验证：MATLAB `preflight_cal48_official.m` 通过（四条指令字节、200 ms/500 ms/20 s 时序、`55 5F 00` 成功判定、非 0 状态失败、回读超时失败、启动门禁条件）；V11.1.10 `preflight_cold_boot.m`、V11.1.11 `preflight_hwt_guard.m` 保留；Keil 双目标 0 错误 0 警告（见构建日志）。产物：`Vehicle_Integrated-v11.1.12.bin` 323180 字节 SHA256 `4498e0483ca3baa84897305a8b46b862ee14ccb8e42a4310ffdf5032456f3f7b`；`Vehicle_Offline-v11.1.12.bin` 138748 字节 SHA256 `cb960a55fdc5f67b4eacd1a6657e9367daa82300c3eb8caae97338024d39c416`。根目录工程已同步重建，加载镜像与 BIN 一致；完整清单见 `SHA256.txt`。

待实车验证：烧录后彻底断电再上电、保持静止约 22 s 到蜂鸣器响，读 `g_hwt_cal_result=1/state=8`、`g_hwt_cal_status_raw=0`、`g_hwt_cal_reply[0..2]=55 5F 00`，并观察静止原始 yaw 不再以约 9°/s 增长、软件重估零偏接近 0；此后移动车再按复位键/PC13 长按（热复位），应快速待机且不重发 0x48。未推送 GitHub、未烧录、未实车验证。

已核 R `RUN-01`、`PWR-01`；E `FIELD-08`、`LOC-07`、`VIS-10`、`VIS-15`、`CAL-02`；Q `OBS-03`、`QR-04` 待技术答疑确认。
