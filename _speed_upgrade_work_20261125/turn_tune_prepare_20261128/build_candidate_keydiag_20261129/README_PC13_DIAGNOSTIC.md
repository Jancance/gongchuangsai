# TURN90PD2 PC13 单趟旋转候选

候选从隔离副本 `build_candidate_keydiag_20261129/3.stm32f407工程` 构建，主工程默认档未改。候选为 `TURN90PD2`，90°单动作，CW计划21/CCW计划20；起始P=2000、D=0。无线 `TUNE2000..TUNE3000` 设置P，`TUNED0000..TUNED1000` 设置D，`TUNE?` 回读暂存/锁存值；P/D只在待机或已验证停车终态可写，START同时锁存，运动期间拒绝写。参考跟随段P/D维持既有4/0.3，在线增益只作用于末段制动律。KEY1/CXL1诊断信息保留。

## PC13 状态

- 首个有效短按事件只在计划21、单动作、底盘和姿态处于安全idle、无故障时接受。它锁存P/D并通过原 CombinedTest 安全及电源流程启动唯一一趟CW90。
- 运行中再按PC13会进入原取消/停车故障出口。程序不启动host KEEP watchdog，也不依赖任何串口命令。
- 正常完成后保留VM、电机使能、完成态及session供只读日志采集。完成态下一次PC13只清除VM请求并调用 `Power_Disable()`，不调用MotionFinish/Rearm、不清状态、不再启动。
- 完成保持期间若安全、RTOS或CAN守卫故障，程序撤销VM并失能。运行故障仍走现有abort与Power_Disable路径。

KEY1用小队列保存按键事件和原始PC13边沿/按下/释放数据，USART忙时保留原帧并在后续诊断窗口重试。TURN1以独立CRC帧携带start_tick和经过有效STOP状态确认后的done_tick。离线工具按32位设备tick回绕计算差值。750ms只作为实测目标，不把profile参考时间当作实测。

## 无线单趟调参

主机工具 `工创赛/scripts/p1_turn_pd_tune_dryrun.py` 默认dry-run、CW、P=2000/D=0；运行时显式 `--execute --port COMx` 才会打开串口。每次live调用限定一个方向和一组P/D；同一会话先通过连续新鲜TMQ与TQ1身份/计划/参数核验，再写入候选并回读、ARM/START、收集完整原始日志和终态停车证据。分析本趟后再选下一组，不批量连续运行。

时间指标从HWT航向相对起始角变化至少0.5°开始，到首次满足误差≤1°且角速度≤3°/s的TMQ样本；另行记录三帧稳定与软件终态。750ms是现场目标；超时或测量缺失时不推荐下一组，只能等本趟日志分析后决定。

运行中的TMQ序号/tick必须前进并连续；重复、回退或超出允许间隔会使本趟失败并请求STOP。失败或异常退出后继续监听，只有收到remote terminal、phase 3/4/5、STOP mask=15、后端inactive、四轮零反馈、本趟ARM token匹配且seq/tick晚于STOP前水位的帧，才报告软件停车确认。物理停稳仍由现场观察确认。

## 验证

2026-11-29全量Rebuild：Integrated 0错误/4条不可达警告（`lift_ruler_adapter.c` 3条、`source_prepare.inc` 1条）；Offline 0错误/3条`lift_ruler_adapter.c`不可达警告。主机fake-transport 34/34、D0/无线P/D/PC13/CXL1源码合同15/15、TURN1 CRC/回绕检查通过。最新AXF与构建日志SHA见 `manifest_pc13_diagnostic.json`。

MATLAB R2020a的D=0 P-first结果复用既有 `_speed_upgrade_work_20261125/heading_turn_analysis_20261128/target075_p_first_sweep/REPORT.md`。18个模型方向/电机工况中6个达到软件终态，首次到位1.79至2.04秒，均未达到0.75秒目标。模型结果不证明现场旋转时间。D=0模型记录来自既有R2020a仿真；目标固件副本本身已能接受D=0，MATLAB报告中“当前固件不支持D=0”的文字针对更早基线，不能套用到本隔离副本。

## 规则分类与边界

R检查 `RUN-01/04/07`、`FIELD-06`、`PWR-01`。此固件属于隔离调试入口，不能据此改变比赛自主运行规则或场地限制。E检查 `MOT-02`、`RUN-06`。Q `FIELD-05`、`OBS-03`、`QR-04` 继续待技术答疑确认。

CXL1前版候选已在COM17只读采集一趟（2237有效TMQ、sent_commands=0）；含雷达门禁修复与无线P/D写入的当前候选尚未下载或复测。未复位、未再启动硬件。后续现场按用户确认的单趟流程执行；每趟日志分析后再选择下一组。

## 文件

- 隔离Keil工程：`3.stm32f407工程/gongxun-f407.uvprojx`
- Integrated全量Rebuild日志：`keil_integrated_d0_full_rebuild_20261129.log`
- Offline全量Rebuild日志：`keil_offline_d0_full_rebuild_20261129.log`
- 候选源变更补丁：`keydiag_pc13.patch`（已对 `build_candidate/3.stm32f407工程` 通过 `git apply --check`）
- 源合同检查：`../../turn_cw_live_20261127/software_check_20261129/source_contract_check.py`
- 被动日志解析和样例测试：`../../turn_cw_live_20261127/software_check_20261129/summarize_turn_monitor.py`、`test_turn_monitor.py`


## CXL1取消来源诊断追加（2026-11-29）

活动态首次cause=1会在请求及状态清理前锁存13字段快照，heading首次trip入口保留兜底。Combined request和heading request分别在被消费或清零前取局部值。终态STOP早退不会生成假取消帧。锁存路径只复制定长字段，CXL1格式化、CRC和发送放在既有诊断窗口。pending保留首条快照，USART忙时重试。PC13 abort、串口STOP、MotionStop的source tag为1、2、3；PC13和串口START每次启动重置为UNKNOWN=0。

字段顺序为设备tick、trip原因、turn-local状态、combined状态、触发时combined request、触发时heading request、KEY事件计数、PC13原始电平、原始边沿tick、按下tick、释放tick、串口运动状态、source tag。帧为CXL1加13个十进制字段及CRC16。TMQ模式和monitor入口未改，未知帧仍保留在raw捕获中。

CXL1版本首次捕获已完成；更新的隔离代码Integrated/Offline各0错误，分别有4/3条既有不可达警告。D0/无线P/D合同15/15、CXL1及门禁合同13/13、TURN1 CRC/tick-wrap解析通过。源码GBK/CRLF保持正常。

在补充的09:38:34被动记录前，根因仍未知；此前两份日志与交接中记录的KEY帧不一致，不能据此判断。

软件入口差异已核实；09:38 CXL1记录进一步确认该趟未收到第二次PC13事件。

规则核对R RUN-01/04/07、FIELD-06、PWR-01；E MOT-02、RUN-06；Q FIELD-05、OBS-03、QR-04仍待技术答疑。纯诊断改动不需要MATLAB。未开COM、未发TX、未下载、未复位或动车。


## 2026-11-29 雷达舵机离场门禁误停（根因已定位，修复版未下载）

COM17只读记录 `_speed_upgrade_work_20261125/turn_run_20261129/live_monitor/20261129_093834_378600.raw` 共2237个有效TMQ，监视发送命令数为0。KEY1启动事件在设备tick 78640；CXL1在79747，CRC `9D5D`有效，字段显示 trip_cause=1、turn-local state=3、combined state=4、combined/heading request均0、KEY event_count仍为1、source tag=UNKNOWN(0)。HF1显示HWT新鲜（角/率16/17ms）、串口错误0、后端state1/cause0；RPM遥测全零，随后VM关闭，末端trip3/backend cause9。软件日志不能确认车体物理停稳。

根因是 `APP_TURN_TUNE_ACTIVE=1` 且 `APP_BASELINE40_ACTIVE=0` 时，底盘第一次进入HR_RUN仍落入通用雷达舵机离场检查。工程没有调用 `RadarServo_Init()`，`g_radar_servo_state`保持0；`RadarServo_OnDeparture()`因此返回失败，代码调用`App_CombinedTestStop(3U)`。该函数把非手动原因标成combined state=4，随后仍调用`App_HeadingRuntimeTrip(1U)`，所以遥测表面看到的trip=1是后续通用停止码，不是PC13二次取消。KEY事件数未增加，与此结论一致。

同一 `APP_TURN_TUNE_ACTIVE` 配置也用于此前无线P/D候选；无线参数写入不是原因，但该候选会走同一门禁。直线/基线入口的 `APP_BASELINE40_ACTIVE` 可绕过这条检查，解释了不同入口现象。代码已在隔离候选中增加 `!APP_TURN_TUNE_ACTIVE` 限定，只让旋转调试跳过无关舵机检查；其他路径和P/D不变。

修复后Integrated/Offline均0错误，分别有4/3条原有不可达警告；13项CXL1及雷达门禁源码合同通过，补丁可应用到已记录基线。MATLAB不适用：这是隔离调试入口的无关设备检查门禁，不涉及控制模型或参数。核对R `RUN-01/04/07`、`FIELD-06`、`PWR-01`；E `MOT-02`、`RUN-06`；Q `FIELD-05/OBS-03/QR-04`仍待答疑。修复版未下载、未现场验证；下一步需要用户下载该版后再开只读监视，做一趟确认。
