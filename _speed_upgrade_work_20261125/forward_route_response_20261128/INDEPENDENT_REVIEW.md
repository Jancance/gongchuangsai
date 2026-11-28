# 6.1-sol high 最终独立复核（2026-11-28）

结论：**PASS（软件候选与隔离产物）**。仅检查源码、回放、Keil构建、AXF符号和反汇编；不等于下载或实车验收。

- ARM回放三个配置各12条轨迹/828步/848项断言，0失败；三列内部修正、量化输出和滤波值对MATLAB差值为0。
- 四隔离构建均0错误：默认Integrated 1条既有`source_prepare.inc(229)`不可达警告，默认Offline无警告；reference10/candidate20均另外有3条机构路径配置排除警告。主工程三个AXF前后哈希一致。
- `candidate20.axf`反汇编确认`AppInput_KeyStep`→PC13事件→`AppChassis_SpeedTrialKey`；10ms CAN任务调用`AppChassis_Zone2CanStep`，其中顺序执行`SpeedTrial_CheckBeforeCan`、条件CAN owner、`ChassisAuto_Zone2SafetyReport`及`SpeedTrial_Step`；TaskA调用低优先级`AppChassis_SpeedTrialLog`。日志共用出口调用`App_DebugSendString`。
- 编译候选宏为2，隔离字段Field2/前进mode2/direction0/Integrated0/Stage1=0；运行分支跳过`StartupPose_Init`、扫码、视觉、Zone2/Region、机械臂和Stage任务服务。默认宏0路径保留。
- CAN选项配置检查实际使用`CAN1_ReadWheelOptionsBounded`及`CAN1_ExchangeSingleWindow`，发送`0x1A 0x6B`并验证回复，不是stub。
- app_speed_trial160.inc和heading_controller.c的LF行尾与HEAD恢复一致；其他文件保留各自格式。AXF identity、10个最终源码SHA及全部日志见`verification_20261128_123415/manifest.json`与项目副本。

尚未完成：无线链路/当前板载镜像读取、AXF下载、reference10和candidate20现场各一趟、实尺及车道包络。需求R `RUN-01/04/07`、`FIELD-06`、`PWR-01`；E `LOC-02/07`、`MOT-02/04`、`RUN-06`、`CAL-02`；Q `FIELD-05/OBS-03/QR-04`仍待技术答疑确认。
