# 2026-12-15 两种下载模式构建补充

本次更正：

- `VEHICLE_RADAR_SCAN_ENABLE=0`：人工地图 + Pi A*，PB7/TIM4_CH2 `RADAR_SERVO2_DEPLOY_DEG=170°`。
- `VEHICLE_RADAR_SCAN_ENABLE=1`：雷达 + F407 A*，PB7/TIM4_CH2 `RADAR_SERVO2_DEPLOY_DEG=170°`。
- `ZONE2_QR_STRAIGHT_SIDE_MM` 恢复为原路径几何值 `480 mm`；此前把150 mm写入该路径偏置是错误的，已撤回。
- `ZONE2_QR_SPEED_MM_S=400 mm/s` 保留为扫码节点速度上限。

隔离 `Vehicle_Integrated` 构建：

|模式|结果|AXF SHA256|
|---|---|---|
|0 人工地图 + Pi A*|0错误、0警告|`D6987BDF7BD54300F2C2F5BA8316262FE296BABA2DAB14E152F813593EB51729`|
|1 雷达 + F407 A*|0错误、0警告|`CF088FC85A63ED7A52C04A3867CE1CEE78A713AE0CA8AC7EDD299F3AE36B0D0C`|

这两次是隔离构建，不是下载、烧录或实车验证。

扫码“读码后从当前速度/位置动态重建剩余S曲线”尚未实现；当前提交不宣称该动态续接已完成。


## 2026-12-15 扫码点Y坐标与当前验证增补

- 按用户明确要求，将 `ZONE2_QR_Y_MM` 从350 mm改为300 mm；`FIELD_SCAN_Y_MM` 当前也是300 mm，遮挡分支与未遮挡分支的扫码点Y一致。PB7/TIM4_CH2 舵机2展开宏两个配置分支均为170°。
- MATLAB R2020a契约模型验证扫码点(1200,300) mm、前置150 mm处400 mm/s，并检查读码事件以当前位置/400 mm/s为初值接入连续S曲线。此项是数学模型，不证明当前固件已实现事件时动态重规划。
- Keil ARMCC 5.06u7隔离副本 `Vehicle_Integrated`：`VEHICLE_RADAR_SCAN_ENABLE=0` 和 `=1` 均0错误、0警告；AXF SHA256分别为 `85B71646EB60EE65AF1142A049319EB6173E61680357ACD86FC3CF2D9F112F5D`、`C655043085D0F7309C27E35464F7E0018A31BEA45B6D8EF5AEB7360630DC6EFE`。
- 仍未实现：收到有效任务码时按实测位姿/速度重建余下轨迹。现有 `AppZone2_OfferTaskCode()` 仅记录任务码，速度轨迹预先生成。未下载、未读板、未实车测试；完整扫码速度需求尚未完成。
- 规则核对：R `QR-01`（任务码语义不变）、`RUN-01`（自主运行）、`RUN-04`（停滞计时）、`FIELD-06`（车体包络）；本轮坐标/速度策略属E，未改变规则；Q `QR-04`继续待技术答疑。
