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
