## 2026-12-16 V11.1.10 冷上电 HWT101 0x48 校准与热复位复用（E）

基于 V11.1.9，按用户要求改为：**冷上电（POR/BOR）那一次在蜂鸣器响前完成陀螺仪校准；之后移动车或热复位不再重新校准，直接复用已保存的零偏/漂移。** 烧录工程 `handoff/firmware_v11.1.10/3.stm32f407工程/gongxun-f407.uvprojx`，实车选 Vehicle_Integrated；香橙派沿用 V11.1.6。未推送 GitHub、未烧录、未实车验证。

改动文件：`CHASSIS/USER/heading_source.c/.h`、`app_zone2.c`、`main.c`。

- **复位来源**：`Watchdog_Init()` 已把 `RCC->CSR` 复位标志保存到 `g_reset_flags` 后清除；`App_HeadingSourceBootInit()`（`main()` 中 `Watchdog_Init()` 之后调用）以 `PORRSTF|BORRSTF` 判定冷上电，其余（`SFTRST`/`PINRST`/`IWDGRST`/`WWDGRST`/`LPWRRST`）视为热复位。
- **冷上电**：作废旧备份，`g_hwt_bias_ready=0`；启动门禁 `BootReady_HwtCalibrationStep()` 在平台就绪且 HWT 帧有效/新鲜、`g_hwt_version_state==0`、开机≥500ms 时置 `g_hwt_cal_request=3`，由既有 `Hwt_CalUpdate()` 执行官方 0x48 流程：发 `FF AA 48 01 00` 自动获取零偏 → 静止 20 s → 发 `FF AA 48 00 00` 回正常模式。校准期间 `collect_bias()` 不采样（避免把校准中的跳变当零偏）；0x48 结束且版本查询完成后，再用原有 1 s 静止窗口估软件零偏/漂移并写入 RTC 备份寄存器 `BKP0..4`（magic/version/flags/校验/浮点位）。启动门禁需 0x48 到达终态 + `g_hwt_bias_ready=1` + `g_hwt_version_result==1` 才进入就绪握手，随后 BA1 握手成功才响蜂鸣器；0x48 终态失败（result 2/9 或 state 9）沿用原来“失败不锁死启动”的兜底继续，但静止 20 s 内被扰动会校准失败，需重新冷上电。预计冷上电到可响蜂鸣器约 21–22 s，期间车必须保持静止。
- **热复位**：若备份校验有效，`App_HeadingSourceBootInit()` 直接载入 `rate_bias/yaw_drift`、置 `g_hwt_bias_ready=1` 并锁定 `collect_bias()`；`BootReady_HwtCalibrationStep()` 不请求 0x48、不等静止/软件标定，仅等版本查询成功后进入原准备握手，可在移动车之后直接复位。若热复位但备份无效/损坏或本次为冷上电，则自动走冷上电校准流程。备份区在冷上电时立即作废，避免残留旧值被热复位误用。
- 保留 V11.1.9 的原料区超时降级 `heading_ready` 重算及既有停稳/净空/离站门禁；未改 5 秒超时与 1600 ms 预算。

验证：本机 MATLAB R2020a 运行 `preflight_cold_boot.m` 通过（`preflight_cold_boot.log`）：复位标志判定、备份校验（magic/版本/校验和/NaN/Inf/超范围）、冷上电强制重标、热复位有效复用、无效退化为冷标、0x48 门禁 20 s 时序与失败兜底、校准期间禁采、热复位锁定复用、保存值一致。Keil 两目标重建 0 错误 0 警告（见构建日志）。产物与 SHA256 见 `SHA256.txt`：Vehicle_Integrated-v11.1.10.bin 322200 字节 `f67a0977a29cf257b39afb98946157e3e614e312b887ef93b64e4fcca57de8da`；Vehicle_Offline-v11.1.10.bin 137756 字节 `1901300ede259e3fd746a479ca96a7b7218ff2cf2b50dad4204538f02dbb2259`。根目录 `3.stm32f407工程` 已同步相同源码并重建，加载镜像与发布 BIN 一致。

待实车验证：彻底断电再上电（冷上电），车上保持静止直到蜂鸣器响（约 21 s），确认 0x48 校准完成（监视/调试可看 `g_hwt_cal_result/g_hwt_cal_state/g_hwt_rate_bias_dps/g_hwt_yaw_drift_dps` 及静止时原始 yaw 不再快漂）；此后移动车再按复位键或 PC13 长按复位（热复位），应无需等待静止即可待机，不重发 0x48。已核 R RUN-01、PWR-01；E FIELD-08、LOC-07、VIS-10、VIS-15、CAL-02；Q OBS-03、QR-04 待技术答疑确认。
