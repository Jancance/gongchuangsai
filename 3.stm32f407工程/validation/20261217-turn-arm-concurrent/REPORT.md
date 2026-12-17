# 2026-12-17 工位原地转向：尝试机械臂与底盘转向同时开始

## 第三趟日志（tmp/dap-20261217-221835.jsonl，完整一趟，8 段全过）
- 粗加工#1（leg3）：g_stage3_request=1 / IT3 起转 tick 72770s（rem 535mm，g_zone2_station_turn_remaining_ms 当时已 ≤600ms 才放行），IT3 完成 74253s（耗时 1.48s，rem 9.8mm），phase 8→5 STOP 74686s，STATION_WAIT 75209s。
- 粗加工#2（leg6）：起转 156250s（rem 450.7mm），完成 157707s（1.46s），STOP 157900s，STATION_WAIT 158396s。
- 现象：STATION_TURN_ARM_LEAD_MS=600 时，臂预转只在终点原地转向最后 600ms 才发出，臂转出动作正好落在转向尾段，看起来“转向快结束才转出来”。

## 改动
- `CHASSIS/USER/app_zone2.c:55`：`STATION_TURN_ARM_LEAD_MS 600U → 2100U`（终点原地转向 span 固定 2080ms）。
  效果：一进入终点原地转向段（remaining≈2080 ≤ 2100）就放行 RM_Start → IT3（4310→180° + 伸缩 65mm），机械臂与底盘转向同时开始；IT3 约 1.5s，可在转向结束前完成。
- 仅改这一个常量；其余（600mm 提前量、stage3 重试、StreamXY、X 215.5 脉冲 / YAW 181.7、回零门）未动。

## 验证
- Keil 重建 Vehicle_Integrated：0 错误 0 警告，Code=302932。
- 加载镜像 sha256 `b85725877a7a8e6d2402af8dbb90f033b5472c81fa282b894edfb5ce5a47f113`（321,652 B）。
- 监听脚本 sample_timing2.py 新增采样 `g_zone2_station_turn_remaining_ms`，下趟可直接量转向段起止与臂起转重叠。
- 未烧录、未实车验证、未推 GitHub。
