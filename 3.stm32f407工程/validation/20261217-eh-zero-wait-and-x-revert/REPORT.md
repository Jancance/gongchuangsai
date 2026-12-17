# 2026-12-17 回零到位后不再等 0x35 零速（直接 STOP）+ 中间环 X 回退 2.0→0.0（保留 181.7°）

## 用户要求
- 18:02：撤销 `VEHICLE_STAGE3_STANDALONE_RING_X_MM` 中间环 +2.0mm，保留中间环 YAW 181.7°。
- 17:59：`0x3b` 回零结束（flags=3，配合 eh_seen=1 即回零成功）后还轮询 `0x35` 零速、偶发一直非零导致超时，问“0x35 这个可以不要了吧，不要影响比赛进行”。

## 改动
1. `3.stm32f407工程/USER/vehicle_parameters.h:257`
   `VEHICLE_STAGE3_STANDALONE_RING_X_MM {6.7747145f,2.0f,5.1800671f}` → `{6.7747145f,0.0f,5.1800671f}`；YAW 表保持 `{220.7733948f,181.7f,141.7386353f}` 不变。
2. `3.stm32f407工程/CHASSIS/USER/extension_home_only.inc`（回零状态机，UTF-8/CRLF 保留）：
   - 等回零结束分支：`0x3b` 判到回零结束后 `eh_phase=1U` 直接改 `eh_phase=2U`，删除 phase1「轮询 0x35 等零速」分支；
   - 回零后交接分支：phase3（0x3a 状态检查无异常）直接 `eh_phase=5U` 去发 STOP，删除原 phase4「发 STOP 前再等 0x35 零速」；
   - 保留：`0x3b` flags 异常检查、`0x3a` 读写与 0x0c 异常检查、STOP/ENABLE 完整回执、ENABLE 后 phase7/8/9 的 0x3a + 0x35 零速 + 0x36 位置确认与 3.5s HOLD_TIMEOUT、以及 11000/2500ms 总超时；状态 2 启动回零前的 0x35 零速检查不变。
   - 逻辑：0x3b 到位后不再“死等” 0x35 自然归零；改为直接发 STOP（0xfe）主动停，随后 ENABLE，再由原有 phase7/8/9 确认零速+状态+位置后才置 state=4 交接。若 STOP 后 0x35 仍一直非零，则 phase8 重置样本回到 phase7，3.5s 后 eh_fail(3)→启动组 fail(11)→导航 HEALTH 停，保护仍在、不会带转轴进入比赛。

## 原因回顾（17:54 那趟）
监听 `tmp/dap-20261217-175401.jsonl`：启动 tick55584 → TRACK 58117 → tick 68217 `g_eh_first_reason=3` → tick 68794 zone2 phase 8→7、`g_zone2_fault=1(HEALTH)`。DAP 实读：`g_startup_axes_state=5,cause=11`、`g_group_extension_state=5,cause=3`、`g_startup_first_detail=[11,198,68182,3,5,3,0,0,4,3,3,0]`（触发在 startup_group.inc:198），`g_extension_home_elapsed_ms=11000`、`g_eh_first_step=1`、`g_eh_first_command=0x3b`、`g_eh_first_flags=3`、`g_eh_speed_sign=1`、`g_eh_speed_rpm=84`。即回零状态已结束但 0x35 持续报非零速度，卡在 phase1 直到 11s 超时。与 16:42 前两次失败同类。

## 验证
- MATLAB R2020a `precheck.m`：文本守卫 14 项通过（`matlab.log`）——确认 phase1/4 已删、phase0→2、phase3→5、STOP/ENABLE/phase7-9 确认+超时+0x3b/0x3a 检查保留、参数表值正确。**仅文本/结构守卫，非动力学仿真**。
- Keil ARMCC 5.06u7 重建 `Vehicle_Integrated`：**0 Error(s), 0 Warning(s)**；Code=302648 RO=18312 RW=7000 ZI=187080（`keil-integrated.log`）；加载镜像 sha256 `f429decdc6d08c290744221849c7e8d4f9860c857ccbcc35eb0e949e61b11b6e`（321,364 B），AXF 文件 sha256 `c35f84b8201cd1243cfb1cc7d0d76404ae768292312e79cd7a0598406b9055f3`。
- 源码差异：`source.diff`。
- 未烧录、未实车、未推 GitHub。核 R RUN-01/04、PWR-01、MECH-01/02；E 回零等待/放置角参数；Q 不变。
