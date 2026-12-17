# 2026-12-17 工位带原地转向时：转向快完成才发机械臂预转

## 现象（21:12 跑的 38a49184 版日志）
第一次原料区→粗加工区（leg3）：车到终点后先做原地转向/停稳，`tick 722410` 到站票生效那一刻才发 `RM_Start`→IT3 预转（DM→180°），IT3 到 `723962` 才完成（1.55 s）。
原因：`region_dispatch.inc:571` 的启动基准门在接近途中一直 return（`g_region_startup_reference_state` 首站前为 0），到站前无法派发。

## 用户要求
- 工位需要原地旋转时：不同于“快到了就转臂”，要等旋转快完成时才把机械臂转出来；
- 不需要原地旋转的工位：保持提前量发 IT3（600 mm）。

## 改动（5 个源文件）
1. `app_zone2.c`
   - 新增 `STATION_TURN_ARM_LEAD_MS 600U`、`g_zone2_station_turn_remaining_ms`；
   - `motion_batch` 在 stationary turn section 中记录该 section 剩余时间（由 `pose->now_ms-s_section_ms` 与 `end` 计算，非转向段置 0xffffffff）；
   - 新增 `AppZone2_StationTurnHold()`：仅当 `phase==TRACK && s_station_incoming` 且本腿终点 section 是 stationary radar turn 且当前不在该转向 section 或剩余 >600 ms 时返回 1（阻止提前派发）；到站/进入 STOP 后自动放行（防死锁）。
   - 另含工作区已有的另一处改动（station_terminal_clear 仅诊断、不再报 REFERENCE 停，来自 20:52 构建 38a49184），本次一并保留。
2. `app_zone2.h`：声明 `AppZone2_StationTurnHold()`。
3. `region_dispatch.inc`
   - 启动基准门：接近中若 `VehicleArm_ReferencesReady() && it_at_top()` 直接把 `g_region_startup_reference_state` 置 2（不再等停稳）；否则非 source 仍按原逻辑等停稳；source 保持即使未置位也放行；
   - 在 `memset(&request...)` 前加：`if(AppZone2_StationTurnHold())return;`。
4. `vehicle_arm.c/.h`：导出 `VehicleArm_ReferencesReady()`（= 原静态 `SingleTeach_ReferencesReady()`）。
5. 早前改动保持：`VEHICLE_STATION_PREPARE_DISTANCE_MM 600`、stage3 启动 800ms 重试、StreamXY 保留、X=0.6830428f(215.5 脉冲)/YAW 181.7、`source_mcu_cycle` 不动。

## 验证
- MATLAB R2020a 文本守卫 18 项 PASS（无动态仿真/实车验收）。
- Keil 重建 `Vehicle_Integrated`：0 错误 0 警告，Code=303000。
- 加载镜像 sha256 `1bf46159cdfae15b945f6a0e37f8746d88befd449439f96d75fbd17a08057370`（321,724 B）；AXF sha `ecc94f22…`。
- 未烧录、未实车、未推 GitHub。

## 预期实车
- 原料区（无终点原地转向的站位）照旧在 600 mm 提前量发 IT3。
- 粗加工/暂存等终点带 90° 原地转向的工位：车道到终点后原地转向开始，转完前 600 ms 才发 IT3；臂在转向快结束时开始转出（不是停稳后 1.55 s 才开始）。
