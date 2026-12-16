## 2026-12-16 V11.1.11 0x48 校准去除软件静止/越限判定（E）

基于 V11.1.10。首次冷上电实测暴露：HWT101 校前原始零偏约 +8.97°/s，原 `Hwt_CalUpdate()` 的 trip 判定以绝对 |wz|>2°/s 判移动，导致 0x48 启动 2 ms 即失败（result=2/state=9/cause=4/trip_kind=1）。现改为：0x48 任务校准不做软件静止/越限判定，只按官方流程发 `FF AA 48 01 00` → 等满 20 s → 发 `FF AA 48 00 00`，退出成功即记 result=1；A6 静态试验保留原阈值。通讯/校验/安全中止、20 s 计时、启动门禁与失败兜底保留。改动仅 `CHASSIS/USER/hwt101.c`（保持 GBK）。

继承 V11.1.10：冷上电（POR/BOR）在蜂鸣器响前完成 0x48 + 软件零偏/漂移标定并写入 RTC 备份寄存器；热复位（复位键/PC13 长按/看门狗）跳过校准、复用备份并锁定软件标定，仅等版本查询后进入握手。继承 V11.1.9 原料区视觉超时降级 `heading_ready` 重算；其余停稳/净空/离站门禁未改。烧录工程 `handoff/firmware_v11.1.11/3.stm32f407工程/gongxun-f407.uvprojx`，实车选 Vehicle_Integrated；香橙派沿用 V11.1.6。

验证：MATLAB `preflight_hwt_guard.m` 通过（0x48 9°/s 零偏+角度归零下 20 s 成功；A6 保留阈值；通讯中止保留），V11.1.10 `preflight_cold_boot.m` 保留；Keil 双目标 0 错误 0 警告（见构建日志）。产物：`Vehicle_Integrated-v11.1.11.bin` 322208 字节 SHA256 `ce7aed5067a4ed8cf14cdf2b5cc3fb91c669ecd47e11b2fe82e48a30679c1077`；`Vehicle_Offline-v11.1.11.bin` 137764 字节 SHA256 `6826c7fa23b7c613933c8b6fa6d6563b05dc99f9bae1c64424ef2deca93d977f`。根目录工程已同步重建，加载镜像与 BIN 一致；完整清单见 `SHA256.txt`。

待实车验证：烧录后彻底断电再上电，保持静止约 21 s 到蜂鸣器响，确认 `g_hwt_cal_result=1/state=8`，且静止时原始 yaw 不再以约 9°/s 增长（模块零偏被清掉、软件重估零偏应接近 0）；此后移动车再按复位键/PC13 长按（热复位），应快速待机且不重发 0x48。注：当前 0x48 无单独模块回读报文，以三步完成且无通讯/安全中止为成功。未推送、未烧录、未实车验证。

已核 R `RUN-01`、`PWR-01`；E `FIELD-08`、`LOC-07`、`VIS-10`、`VIS-15`、`CAL-02`；Q `OBS-03`、`QR-04` 待技术答疑确认。
