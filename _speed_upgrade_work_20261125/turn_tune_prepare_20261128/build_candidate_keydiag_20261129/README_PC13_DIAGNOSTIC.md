# TURN90PD2 PC13 单趟旋转候选

候选从隔离副本 `build_candidate_keydiag_20261129/3.stm32f407工程` 构建，主工程未触碰。当前计划固定为 CW90、PLAN21、单动作，P=2000、D=0。目标副本的 `turn_brake.h` 已将D下限放到0且保留大于1000时回退300；运行时 staged/locked D 默认都是0。无线数字 `TUNE` 和 `TUNED` 均拒绝，`TUNE?` 仍只读。原始KEY1诊断信息保留。

## PC13 状态

- 首个有效短按事件只在计划21、单动作、底盘和姿态处于安全idle、无故障时接受。它锁存P/D并通过原 CombinedTest 安全及电源流程启动唯一一趟CW90。
- 运行中再按PC13会进入原取消/停车故障出口。程序不启动host KEEP watchdog，也不依赖任何串口命令。
- 正常完成后保留VM、电机使能、完成态及session供只读日志采集。完成态下一次PC13只清除VM请求并调用 `Power_Disable()`，不调用MotionFinish/Rearm、不清状态、不再启动。
- 完成保持期间若安全、RTOS或CAN守卫故障，程序撤销VM并失能。运行故障仍走现有abort与Power_Disable路径。

KEY1用小队列保存按键事件和原始PC13边沿/按下/释放数据，USART忙时保留原帧并在后续诊断窗口重试。TURN1以独立CRC帧携带start_tick和经过有效STOP状态确认后的done_tick。离线工具按32位设备tick回绕计算差值。750ms只作为实测目标，不把profile参考时间当作实测。

## 验证

Integrated构建0错误、4条既有不可达警告，其中3条来自 `lift_ruler_adapter.c`，1条来自 `source_prepare.inc`。Offline构建0错误、3条既有 `lift_ruler_adapter.c` 不可达警告。15项源合同检查和TURN1 CRC/回绕边界测试通过。Integrated AXF SHA-256为 `84067750a854836325fe9306761595776d680310795c9d6e60d0c206fa4e0bcc`。Offline AXF SHA-256为 `554090c50c8a5d49e36817c30b40968db2f1e3679d9ea096d0e661b18df44f3d`。完整清单、日志SHA、源码SHA及差异见 `manifest_pc13_diagnostic.json` 和 `keydiag_pc13.patch`。

MATLAB R2020a的D=0 P-first结果复用既有 `_speed_upgrade_work_20261125/heading_turn_analysis_20261128/target075_p_first_sweep/REPORT.md`。18个模型方向/电机工况中6个达到软件终态，首次到位1.79至2.04秒，均未达到0.75秒目标。模型结果不证明现场旋转时间。D=0模型记录来自既有R2020a仿真；目标固件副本本身已能接受D=0，MATLAB报告中“当前固件不支持D=0”的文字针对更早基线，不能套用到本隔离副本。

## 规则分类与边界

R检查 `RUN-01/04/07`、`FIELD-06`、`PWR-01`。此固件属于隔离调试入口，不能据此改变比赛自主运行规则或场地限制。E检查 `MOT-02`、`RUN-06`。Q `FIELD-05`、`OBS-03`、`QR-04` 继续待技术答疑确认。

独立源码与构建复核已通过。未开串口、未下载、未复位、未操作硬件。后续现场运行由用户通过PC13执行，host端只用既有 `p1_serial_motion.py --action monitor --port COM17 --mode 3` 被动保存原始日志；本轮没有启动monitor。

## 文件

- 隔离Keil工程：`3.stm32f407工程/gongxun-f407.uvprojx`
- Integrated构建日志：`3.stm32f407工程/turn_candidate_integrated_20261129.log`
- Offline构建日志：`3.stm32f407工程/turn_candidate_offline_20261129.log`
- 源合同检查：`../../turn_cw_live_20261127/software_check_20261129/source_contract_check.py`
- 被动日志解析和样例测试：`../../turn_cw_live_20261127/software_check_20261129/summarize_turn_monitor.py`、`test_turn_monitor.py`


## CXL1取消来源诊断追加（2026-11-29）

活动态首次cause=1会在请求及状态清理前锁存13字段快照，heading首次trip入口保留兜底。Combined request和heading request分别在被消费或清零前取局部值。终态STOP早退不会生成假取消帧。锁存路径只复制定长字段，CXL1格式化、CRC和发送放在既有诊断窗口。pending保留首条快照，USART忙时重试。PC13 abort、串口STOP、MotionStop的source tag为1、2、3；PC13和串口START每次启动重置为UNKNOWN=0。

字段顺序为设备tick、trip原因、turn-local状态、combined状态、触发时combined request、触发时heading request、KEY事件计数、PC13原始电平、原始边沿tick、按下tick、释放tick、串口运动状态、source tag。帧为CXL1加13个十进制字段及CRC16。TMQ模式和monitor入口未改，未知帧仍保留在raw捕获中。

最终Keil Integrated/Offline均0错误、0警告。15项D0合同、12项CXL1合同和现有TURN1 CRC/tick-wrap解析测试通过。源码GBK/CRLF检查通过。完整源码/AXF/build log SHA见manifest，构建日志为隔离工程下cxl1_integrated_build.log和cxl1_offline_build.log。

问题根因仍未知。任务输入描述的运行有KEY1 event1启动tick约201287，约1.1秒后trip=1、随后trip3/VM关闭；但本机可定位的两份08:10:20和08:20:12 monitor JSONL未包含KEY1帧。两份文件都记录HF1 trip=1/phase2/backend cause0、source_valid=1、HWT年龄新鲜、UART错误0、遥测轮速全0，之后trip3/backend cause9且VM/PE2关闭。11月27日可解析CW/CCW运行均为trip0正常完成、VM/PE2保持开启，不能证明同一故障。用户补充reference10及旧旋转也出现类似VM短开关现象，尚无对应原始日志可核。

软件入口差异已核实：当前旋转候选APP_TURN_TUNE_ACTIVE分支将PC13分别处理为首次启动、运行中再次取消、成功后关闭VM，并记录KEY1；reference10对应分支直接置combined cancel request；普通heading-session分支按TEST_MODE将取消写入combined或heading request。这个差异尚不足以解释trip，不能当作根因结论或修复。CXL1仅为下次复现增加记录。

规则核对R RUN-01/04/07、FIELD-06、PWR-01；E MOT-02、RUN-06；Q FIELD-05、OBS-03、QR-04仍待技术答疑。纯诊断改动不需要MATLAB。未开COM、未发TX、未下载、未复位或动车。
