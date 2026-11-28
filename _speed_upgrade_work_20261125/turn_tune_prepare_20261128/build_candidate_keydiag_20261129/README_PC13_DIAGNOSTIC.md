# PD075 PC13 取消事件诊断候选

此副本从 `build_candidate/3.stm32f407工程` 派生，只增加 PC13 消抖事件诊断帧 `KEY1`。原有 PC13 取消请求和停车逻辑保留；90°曲线、P/D、速度限制、HWT门限和无线协议没有改动。原 PD075 AXF 未修改。

## 下载

用本工程打开 `3.stm32f407工程/gongxun-f407.uvprojx`，选择 `Vehicle_Integrated` target。下载文件为 `3.stm32f407工程/Objects/Vehicle_Integrated/Vehicle_Integrated.axf`。`Vehicle_Offline.axf` 不用于车体。

诊断 Integrated AXF SHA-256：`74b05002c5af16b77181a9a04fc4f64680808e66decef5fb7b54c71d416fc137`

## KEY1 记录

只有固件接受 PC13 短按事件时才发送一条 CRC16-CCITT 帧：

`KEY1,tick_ms,raw_pc13,last_raw_edge_tick,press_tick,release_tick,event_tick,event_count,start_key_count,combined_state,combined_request,heading_phase,heading_trip,crc16`

`press_tick` 与 `release_tick` 可用于判断低电平持续区间；`combined_request=2` 表示取消请求已置位。若之后仍出现 `trip=1` 却没有 `KEY1`，应继续查其他 `App_CombinedTestStop(1)` 路径。无线采集器不解析 KEY1，但会保留在 `uart1.raw`。

## 验证和边界

- `Vehicle_Integrated`：0 错误、0 警告。
- `Vehicle_Offline`：0 错误、3 条未修改的 `lift_ruler_adapter.c` 不可达语句警告。
- 无线 fake-transport 测试：单独重跑 25/25 通过；KEY1 CRC 样例检查通过，原 TMQ parser 会忽略 KEY1，原始串口记录保留其字节。
- 仅为诊断改动，没有运行 MATLAB，因为控制律、轨迹和运动参数都未改变。
- 尚未下载、尚未做车辆测试。下载后仍需同会话核验 `TURN90PD2`、HWT、VM/PE2 和四轮零速，再只运行一趟；失败后不自动重试。

需求：R `RUN-01/04/07`、`FIELD-06`、`PWR-01`；E `MOT-02`、`RUN-06`；Q `FIELD-05`、`OBS-03`、`QR-04` 仍待官方答疑。
