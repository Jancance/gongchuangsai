# 2026-12-17 19:08 实车故障修复：stage3 启动短重试 + 原料区提前转臂（600mm + 放开启动基准门）

## 19:08 那趟的问题（tmp/dap-20261217-190756.jsonl）
- 跑到 leg6（第二次粗加工）到站瞬间：`g_stage3_state 6→9`、`g_stage3_fault 0→2`、`g_stage3_rejected 0→1`，下一拍 `g_zone2_fault=8`(STATION) 停。
- 机制：`RM_Start` 发 `g_stage3_request=1`；`Stage3_Service` 首拍就有一项启动门不满足 → `g_stage3_rejected++`；随后 `RegionDispatch_Service` 判 `g_stage3_run!=rm_task.run_id` → RM 停止 → `S3_Fail(2U)` → STATION 故障。
- 同一位置 18:17 趟是过的，属瞬态时序问题；且第一次粗加工（X=215.5 脉冲生效）正常，与本轮参数无关。

## 改动
1. `CHASSIS/USER/stage3_cycle.inc`
   - 新增 `S3_START_RETRY_MS 800U`、`s3_start_retry/s3_start_retry_tick`、`Stage3_StartPending()`。
   - `request==1` 被 `!g_stage3_config_ready` / `!S3_Platform()` / `SourceBodyStep_WheelWindow()` / `g_it_request` 拒时：首次不记 rejected、置重试标志；后续每拍再试，**800 ms 内**成功即正常启动并清标志；超时后清标志、`g_stage3_rejected++`（恢复原报错停逻辑）。
   - `request==9` 停请求会清重试；成功路径 `++g_stage3_run`、`S3_ReplayBegin` 未动。
2. `CHASSIS/USER/region_dispatch.inc`
   - 故障判定 `g_stage3_run!=rm_task.run_id` 加 `&& !Stage3_StartPending()`：重试窗口内不判死；窗口过后照旧报错。
   - `:571` 启动基准门：`g_region_startup_reference_state!=2U` 时，若 `station.kind==APP_ZONE2_SOURCE && AppZone2_StationApproaching()` 不再 return，直接提前派发源区任务 → `RM_Start` IT3(180°+65mm) 在到站前发出（实测第一次原料区就是被这条挡到停稳才转臂）。
3. `USER/vehicle_parameters.h:90`
   - `VEHICLE_STATION_PREPARE_DISTANCE_MM 400.0f → 600.0f`（第二次原料区转完只比到站早 57 ms，加大提前量）。
4. 未动：`source_mcu_cycle.inc` 的 `StreamXY` 视觉底盘纠偏、中间环 X=0.6830428f(215.5 脉冲)/YAW 181.7 均保留。

## 验证
- MATLAB R2020a 文本守卫 19 项 PASS（只做源码文本比对，不做动态仿真/实车验收）。
- Keil 重建 `Vehicle_Integrated`：**0 错误 0 警告**，Code=302856。
- 加载镜像 sha256 `4d5d1d634f6e712a3f35c2e81a903ddc55b09cff465683a61878220a5010c525`（321,572 B）；AXF 文件 sha256 `7abfafcc…`。
- 监听脚本新增采样字段（`sample_timing2.py`）：`g_it_request/state/action/rejected/cause`、`g_stage3_request/config_ready`、`g_low_state/fault/request`、`g_source_body_step_request/state/reason`、`g_stage3_cycle_mode`、`g_region_startup_reference_state`、`g_region_state`、`g_pzq_near_state`、`g_it_auto_state`、`g_vehicle_arm_state`、`g_stage3_carrier_yaw/pick_depth`、`g_region_dispatch_rejected` 等，复现即可定位被拒的具体条件。
- 未烧录、未实车、未推 GitHub。
