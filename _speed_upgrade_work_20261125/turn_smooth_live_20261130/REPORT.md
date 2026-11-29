# 平顺旋转候选现场启动复位

2026-11-30（北京时间）。用户确认下载平顺版 `Vehicle_Integrated` 并授权一次 CW90 对照，首趟中止后另授权一次重试。两次均为 PLAN21、暂存 P=2.750、D=0。

| 尝试 | START 前最后一帧 TMQ（seq / tick ms） | START 后首帧 TMQ（seq / tick ms） | 首帧接收延时 |
|---|---|---|---:|
| 01 | 718 / 71730 | 1 / 10 | 约 47 ms |
| 02 | 815 / 81430 | 1 / 10 | 约 47 ms |

- 首次被动预检取得 40 帧有效 TMQ、零间断、零发送，HWT 数据新鲜、VM/PE2 关闭、四轮反馈零速。首趟中止后，被动监听最后 12 帧连续待机，重新确认同样状态。每次启动均在同一串口会话内完成新鲜状态、TQ1 暂存参数回读和 ARM 应答。
- 两次首个重启样本均先于主机 STOP。随后才出现 `CXL1`，来源 2 是串口 STOP，设备 tick 分别 29、38 ms。已保存 RX/TX 原字节和事件。两次均缺少 START 后参数锁存回读、原会话停车确认和有效转动样本。没有可比较的平顺、起步或到位数据。
- 第二次之后被动监听 55 帧有效，末 40 条均为故障终态 `phase=5/trip=1/remote_state=3`、后端 inactive、四轮反馈零速、VM/PE2 关闭。板端测的是数字状态和反馈。现场物理状态仍由操作者确认。
- Horco CMSIS-DAP `6afaae24` 以运行中只读方式附着。Flash 132920 字节与平顺版 Integrated 加载段逐字节一致，核验 AXF SHA-256 `77b31e9058b184469c5dae3c34f84faf6adde10797e72cc2f384bae7752c694c`。两次快照 CPU 为 RUNNING，PE2 为低，启动保存的 `g_reset_flags=0x0E000000` 为 BOR、PIN、POR，`g_reset_iwdg=0`。重启后 CFSR/HFSR 为零。复位标志支持电源相关复位，无法区分电池母线、主控稳压输入、3.3 V 或 NRST 的具体瞬态。
- START 先请求进入启动流程，然后等待电源稳定与新鲜 CAN 反馈，之后才到旋转控制。两次 47 ms 回退均早于 1 s 电源稳定门槛和任何已采集的非零后端运动样本。优先排查 START 后的供电切换，重点比对启动瞬间电池端、主控供电和 VM 输入，再决定是否需要量 NRST。当前止于两次已授权尝试，参数与固件未再修改，未执行人工复位或重刷。

原始证据在 `run_01/` 和 `run_02/`，其中运行结论为各自 `result.json`，复位与 Flash 证据为 `run_02/probe_readonly_20261130_012049.json`。

## 第三次请求停在预检

用户另授权一次重试。COM17 只读预检收到 45 帧有效 TMQ，末 12 帧连续，均为待机、HWT 新鲜、VM/PE2 关闭、四轮零反馈。该连续段仍带 `remote_result=4`、`remote_rejected=13`、`remote_accepted=0`。启动工具随后单独打开 COM17，首帧 seq 437、tick 43611 的协议状态相同。固件用结果 4 报告非法命令、帧格式或 CRC 等协议拒绝，现有数据没有此前 13 次拒绝的输入字节。启动工具因此在 `preflight_failed` 退出，`tx.raw` 为 0 字节，本次无 START、无新转动结果、无人工复位。证据位于 `retry03_preflight/` 与 `run_03/`。下一次检查先核对连接端是否持续发数据，并确认新的待机流 `remote_result=0`。

## 软件复核

重新对照旧 `build_candidate_keydiag_20261129` 与平顺版的 2011 个源码、库和工程文件，唯一差异为 `turn_brake.h` 参考 A/J 数值。`App_HeadingRuntimeStep` 先请求 VM，随后通过 `App_HeadingPowerReady` 才在 `HeadingSession_Start/StartReference` 中初始化旋转参考曲线。两次复位证据落在启动阶段，具体触发环节仍待确认。复位原因标志本身只能描述 MCU 的复位类型，不能据此认定某个硬件部件故障。

主机工具此前把设备协议拒绝兼并报告为 `telemetry fault or stale heading`。已在原判定分支里单独报告 `remote_result` 和拒绝次数，原预检拒绝和零发送行为保持。新增回归覆盖设备带已有拒绝状态的冷启动，旋转工具 35 项离线测试通过。回放本次真实串口 RX 得到 `device protocol rejection: remote_result=4, remote_rejected=13`，TX 仍为 0 字节。只改主机诊断信息，未修改 STM32 固件，无运动行为变化或新增 MATLAB 需求。

## 旧版同参数对照完成

用户确认已下载旧版 `build_candidate_keydiag_20261129` 的 `Vehicle_Integrated`，并要求跳过 Flash 回读。版本依据为用户下载确认。第一次打开 COM17 得到之前流中的 `remote_result=4/rejected=13`，工具退出且 TX 为 0 字节。被动监听随后取得 `remote_result=0/rejected=0` 的连续新帧，车端待机、HWT 新鲜、VM/PE2 关闭、四轮零反馈。第二个会话再次通过新鲜状态和 TQ1 预检，仅发送一个 START。

旧版这趟 CW PLAN21 锁存 P=2.750、D=0，无复位、无 trip，板端正常完成，STOP mask 15，四轮反馈 0，VM/PE2 关闭，随后 REARM 回待机。主机发 START 至收到明显偏转为 2.016 s，设备首活动帧至明显偏转为 1.912 s。明显偏转至首次到位 1.702 s，三帧稳定 1.902 s，软件终态 4.207 s，板端终态误差 −0.076°，峰值角速度 216.796°/s。工具仍按历史 750 ms 指标标记 `target_missed`，本趟 `complete=true`，该指标已退出本轮验收口径。现场主观平顺性、实物角度和中心漂移待用户反馈。

结果为平顺版先前两次 START 后约 47 ms 复位，用户确认的旧版这次完整跑完。新版复位都发生在旋转曲线初始化前，目前证据支持关注两版现场启动表现差异，仍需定位触发环节。一次旧版通过未建立重复性，也无法单独分离镜像和未记录的现场条件。此次保留旧版作为当前板载对照，没有改参数或追加动作。原始数据在 `old_baseline_01/`，本趟结果 `old_baseline_01/result_synced.json`。

## 换回平顺版后复现启动复位

用户确认下载平顺版并授权一次复测。COM17 只读得到 41 帧有效遥测，设备待机、VM/PE2 关闭、四轮零反馈、HWT 新鲜，协议拒绝计数为 0。随后同会话内 TQ1 暂存 P=2.750、D=0，ARM 应答后只发送一次 PLAN21 START。

主机发 START 后 46 ms 收到 `seq=1/tick=10`，此前末帧为 `seq=571/tick=57030`。新启动帧的 HWT 尚未有效、接受计数清零、VM/PE2 和后端均为 0。主机随后发送 STOP，收到 `CXL1`（设备 tick 37、来源 2）。原会话缺少参数锁存和停车确认。事后被动收到 55 帧有效遥测，末 40 帧均位于 `phase=5/trip=1/remote_state=3`，后端 inactive、四轮零反馈、VM/PE2 为 0。没有有效起转数据。

事后运行中只读 CMSIS-DAP 读取 132920 字节 Flash，与平顺版镜像逐字节一致。`g_reset_flags=0x0E000000`、`g_reset_iwdg=0`，与前两次同类。旧和平顺版本地 Flash 加载段逐字节比较，只有四个字节不同，恰好对应 `TurnBrake_Init` 的曲线 A/J 浮点字面量，工程 `uvprojx` 和调试设置 `uvoptx` 各自一致。曲线初始化必须先通过 VM 1000 ms 稳定等待及四轮 CAN 新鲜度检查。现有原始帧没有捕获复位前 PE2 实际是否拉高，也没有测量 3.3 V 或 NRST。

当前对照为平顺版三次复位、旧版一趟跑通。复位在更早的 2026-10-31 不同固件中也出现过，见 `../../工创赛/evidence/p1-foundation/2026-10-31/heading_p100/vehicle/retry_incident_review.json`。下一次诊断可在现场确认以既有硬件关断方式切断电机 VM 后，单次观察 START 是否仍导致主控复位，以区分电机电源接通有关的条件与其他启动条件。当前仍为故障终态，复测授权已用完。原始记录和回读在 `smooth_retry_01/`。

## 电机 VM 硬件断开后的启动诊断

同一平顺版，用户授权一次启动诊断，并确认电机 VM 已经被硬件切断、主控仍上电。初读仍是上次 `phase=5/trip=1` 终态，零发送。用户保持电机 VM 断开并手动按一次主控 RESET。随后同一 COM17 会话收齐新鲜待机遥测、完成 TQ1 暂存 P=2.750/D=0 检查和 PLAN21 ARM，应答通过后只发一次 START，约半秒内发一次 STOP。

START 后首条 PE2 高遥测由主机在约 78 ms 收到。STOP 前连续五帧 `seq=482..486`，设备 tick 48130–48530，`remote_state=2`、VM 请求和 PE2 均为 1、后端 inactive、四轮零反馈。主机 START 到 STOP 为 531 ms，期间没有 KEEP。物理电机 VM 切断是用户现场确认，PE2 高是 MCU 侧的输出状态。STOP 后连续 15 帧 `seq=487..501`，同一 ARM token `480/47930`，`phase=5/trip=1/remote_state=3`、VM 请求和 PE2 关闭、后端 inactive、四轮零反馈。`CXL1` 来源 2 对应这次有意发送的串口 STOP。全段无启动回退或复位。

本次保留了原 START 和 MCU 侧的 PE2 动作，同时切断电机 VM。此前三次约 46–47 ms 的复位在本次未复现。证据支持优先查硬件开关软件控制档后的 VM 实际接通过程，现阶段仍无法区分带载浪涌、供电连接、地回路或其他现场因素。下一次若继续缩小范围，可在断电后断开所有 VM 负载，确认不会驱动电机，再按单次授权核查电源板空载接通 VM 时主控是否复位。当前诊断结束，保持 VM 硬件关断及软件终态。原始记录在 `vm_cut_01/`。

已核 R `RUN-01/04/07`、`FIELD-06`、`PWR-01`，E `MOT-02/04`、`RUN-06`，Q `FIELD-05`、`OBS-03`、`QR-04` 仍待技术答疑确认。
