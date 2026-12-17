# 2026-12-17 粗加工放置中间环 YAW +3°（E）

- 改动：`3.stm32f407工程/USER/vehicle_parameters.h:256`
  `VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG {220.7733948f,180.0f,141.7386353f}` → `{220.7733948f,183.0f,141.7386353f}`
  （粗加工/独立放置三环中的索引 1 中间环 +3.0°，按用户 17:31「先②」及 17:19 口述；角度约定 0°=左、180°=前、270°=右，数值增大为逆时针）。
- 未改：`VEHICLE_STAGE3_STORAGE_RING_YAW_DEG` 暂存表（221.32/180.55/142.29）、其他环位、深度、速度/加速度/停车/故障阈值。
- 生效路径：`VEHICLE_STAGE3_PROFILE_PRESET_ENABLE=1` 时 `g_stage3_target_yaw[3]` 初值为该宏（`stage3_cycle.inc:16`），`S3_RingYaw(ring, storage=0)`（`stage3_cycle.inc:244`）读取；`S3_Config` 目标范围判据 0..270 通过。
- 注意：`stage3_cycle.inc:434/437` 三靶示教命令（n=2/4/6/7）会在当前会话 RAM 写回 `g_stage3_target_yaw[]`；现场若先做了三靶示教则以示教为准，本改动只改默认预设。未发现持久介质保存示教值。
- 验证：
  - MATLAB R2020a：`precheck.m`（解析真实宏文本，12 项断言）PASS；log `matlab.log`。
  - Keil ARMCC 5.06u7 重建 `Vehicle_Integrated`：0 Error(s), 0 Warning(s)；Code=302768 RO=18312 RW=7000 ZI=187080；log `keil-integrated.log`；本次构建 AXF `3.stm32f407工程/Objects/Vehicle_Integrated/Vehicle_Integrated.axf`（2,375,152 B）sha256 `e9c45d157726ee469275b7b9b342c46153352fb359619d489dca776ce44dc31d`。
- 源码差异：`source.diff`（仅上述一行）。
- 需求：核 R RUN-01/04、PWR-01、MECH-01/02；E 粗加工放置角参数（用户口径）；官方 Q 不变。
- 未做：未烧录、未实车验证、未推 GitHub（仅本地提交）。回滚：把 183.0f 改回 180.0f 重编。
