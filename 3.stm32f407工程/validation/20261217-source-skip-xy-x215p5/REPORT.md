# 2026-12-17 ③B：原料区到位取消底盘 XY 纠偏 + 粗加工中间环 X=215.5 脉冲

## 用户要求
- 进行 ③B：原料区到位后不再做底盘 XY 坐标纠偏（`right/forward` 步进），到站用新鲜拍照直接进入轮保持/取料。
- 保持之前“快到工位机械臂提前旋出”（IT3：4310→180° + 伸缩 65 mm）不变。
- 中间环 X（伸缩）目标改为 215.5 脉冲（原 0.0 mm）。

## 改动
1. `3.stm32f407工程/CHASSIS/USER/source_mcu_cycle.inc`（state 2 `sc_bound_batch` 分支）
   - 删除 `SourceBodyStep_StreamXY(...)` 调用（原先每帧视觉偏差 right/forward mm → 底盘自动步进）。
   - 到站判定由“误差进容差”改为“新鲜有效观测 + `V9_HwtReady()`”即 `SourceBodyStep_Stream(...,7U,...)`（idle close）→ `Pixel_Record(PX_LOCK)` → state 5 轮保持 → 两鸣 → state 6 取料。
   - 保留：`Pixel_TimeoutRelease` 超时释放、`SC_ObservationValid`、`Pixel_Record`、轮保持、yaw 对齐（station_body_service 内原逻辑）、非绑定调试分支未动。
   - 未改：`region_dispatch.inc` 的 `RM_Start`（180°/65mm IT3，提前准备）、`app_zone2.c` 的提前准备距离 400 mm。
2. `3.stm32f407工程/USER/vehicle_parameters.h:257`
   - `VEHICLE_STAGE3_STANDALONE_RING_X_MM {6.7747145f, 0.0f, 5.1800671f}` → `{6.7747145f, 0.6830428f, 5.1800671f}`
   - 中间环 X = 0.6830428 mm = 0.6830428×315.5 = 215.5 脉冲 = 24.2438°（4310）。yaw 保持 181.7°。

## 验证
- MATLAB R2020a 文本守卫 `precheck.m`：**PASS，17 项**（StreamXY 已删、Stream7/state5 链保留、超时/yaw/轮保持保留、提前旋出保留、参数值核对）。
  - 仅源码文本检查，不做动态仿真/实车验收。
- Keil ARMCC 5.06u7 重建 `Vehicle_Integrated`：**0 错误 0 警告**，Code=302476（较上版 302732 少 256 B）。
- 加载镜像 sha256：`297c8e6d8d7a27d68a987a358f187b02f25363bc750bc1fea2864879922a3df8`（321,188 B）；AXF 文件 sha256 `76e056e3…`，2,373,752 B。

## 影响与风险
- 省去每趟原料区到站后约 4.9 s 的底盘步进（18:17 日志：12 步 / 4919 ms）。
- 到站 XY 残差不再由底盘补偿，取料使用固定示教目标（yaw 195/165/180，伸缩 164.07/165.97/0 mm），列间是否仍能抓准需实车确认；如抓偏/抓空，回退到 B2（小偏差跳过、大偏差纠偏）或恢复 StreamXY。
- 中间环 X 非 0 后不再走 x==0 的家位快捷分支，会真实发伸缩到 215.5 脉冲。
- 未烧录、未实车、未推 GitHub。

## 规则基线
需求 ID 核对：RUN-01、RUN-04、PWR-01、MECH-01、MECH-02（行为级）；R 规则不变，E 工程选择，Q 无新增。
