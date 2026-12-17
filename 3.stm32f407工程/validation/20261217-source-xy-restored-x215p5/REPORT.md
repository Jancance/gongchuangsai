# 2026-12-17 ③B 修正：恢复原料区视觉底盘 XY 纠偏；保留机械臂到位前旋出；中间环 X=215.5 脉冲

## 说明
前一个提交 `d0d5f88e` 把原料区到位后的底盘 XY 纠偏（`SourceBodyStep_StreamXY`）删除；
用户 18:49 澄清：不是取消视觉纠偏，而是“到位前先把机械臂转出来，到站后做视觉纠偏底盘”，
不要“先做底盘纠偏再把机械臂转出来”。故本提交恢复 `source_mcu_cycle.inc` 原逻辑
（与 `ca17f3c6` 一致），只保留 `vehicle_parameters.h:257` 中间环 X 改动。

## 当前行为（源码）
- 接近工位剩 400 mm（`VEHICLE_STATION_PREPARE_DISTANCE_MM`）时 `offer_station(early)` →
  `RegionDispatch_Begin` → `RM_Start` 发 IT3：`DM→180°` + `EXT→65 mm`（`region_dispatch.inc:213-218`），
  机械臂在到位前转出。
- 到站后进入 `source_mcu_cycle.inc` state 2：视觉每帧 `right/forward`(mm) → `SourceBodyStep_StreamXY`
  驱动底盘小步纠偏，误差进容差后 `Stream(7)`→`Pixel_Record(PX_LOCK)`→state 5 轮保持→两鸣→取料。
- 18:17 那趟 leg5 实测：arm 起转 `g_region_x_prepare_ms=108542` → 完成 `g_region_x_ready_ms=110612`
  → 到站 `STATION_WAIT=111028`（机械臂比到站早 0.42 s 完成）。

## 改动
1. `3.stm32f407工程/CHASSIS/USER/source_mcu_cycle.inc`：撤销 `d0d5f88e` 的删除，恢复到原容差判定 + StreamXY 逻辑。
2. `3.stm32f407工程/USER/vehicle_parameters.h:257`（沿用 `d0d5f88e`）：
   `VEHICLE_STAGE3_STANDALONE_RING_X_MM {6.7747145f, 0.6830428f, 5.1800671f}`
   = 215.5 脉冲（315.5 pulses/mm）≈ 4310 转角 24.2438°；中间环 YAW 181.7° 未动。

## 验证
- MATLAB R2020a 文本守卫 16 项 PASS（StreamXY/容差判定已恢复；提前旋出链在；参数核对）。
- Keil 重建 `Vehicle_Integrated`：0 错误 0 警告，Code=302732（回到 18:17 版本大小）。
- 加载镜像 sha256 `6c49cbf0722780b2b8465264f7669f27128fcd4c5e1dd6da4ada0ac9fe412428`（321,444 B）；
  AXF 文件 sha256 `98cf1083…`。
- 未烧录、未实车、未推 GitHub。

## 待实车确认
- 如果下一次原料区到站仍看到“先底盘纠偏/动，机械臂后出来”，说明提前旋出条件在某些到站没触发
  （`RM_Idle` 需 `!g_chassis_auto_active || (StationApproaching && it_at_top && 伸缩≈回零)` 等），
  需加采样 `g_region_x_prepare_ms / g_source_cycle_state / g_source_cycle_prep` 定位；
  如只是提前量不够，可调大 `VEHICLE_STATION_PREPARE_DISTANCE_MM`（当前 400 mm）。
