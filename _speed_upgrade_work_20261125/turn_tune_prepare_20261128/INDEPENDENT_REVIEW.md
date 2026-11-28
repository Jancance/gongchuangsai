# 旋转在线调参软件准备独立审查（2026-11-28）

当前结论：两项协议/机构运行阻塞已修，17 项 host 测试通过；等待最终隔离构建与身份清单绑定后完成放行。未访问硬件、串口或主工程 AXF；审查者未启动构建。

## 已核证据

- MATLAB 最终先验脚本 `tail_shadow.m` SHA256 为 `ca74a01d4f4ad81709bf465e9557ca78caccd511f36dd34d406f5db282c4bfe3`。实际 R2020a 日志通过；两向各 1001 档 2.000～3.000 的历史轨迹影子计算包含最终整数 RPM 编码。修正后排除 STOP 后等待段，P=3 对 P=2 的整数编码变化为 CW 19/23、CCW 18/21。它不是闭环性能或实车改善证明。
- 已独立重跑 host fake transport 测试，15 项通过。覆盖 CRC/TQ1 架构、配置读回、锁定值不符、缺 STOP、trip/cause、串口丢失及 TQ1/后续 TMQ 同块到达。主机默认 dry-run；需要显式 `--execute` 与 `--port` 才能连接设备。
- 活动默认保持 `VEHICLE_FIELD_MODE_NO_RADAR`、调参开关 0、Integrated=1、Stage1=1。`APP_TURN_BRAKE_TRIAL_ACTIVE` 已恢复 HEAD 原表达式；默认 Tune=0、Turn90=0、BrakeTrial=1、Perimeter=1；隔离候选 Tune=1、Turn90=1、BrakeTrial=1、Perimeter=0。`macro_matrix.json` 的当前源码哈希全部匹配；该矩阵明确仅为静态表达式检查。
- 新运行时入口在 Tune 档选用正常 `AppChassis_CanStep`，不调用 Zone2 CAN 时隙调度；USART1 接收与遥测启用，PC13 只提交取消请求。Integrated=0、Stage1=0 排除任务启动，Zone2 运行宏保留仅供共享编译依赖。
- 正常完成后重开按 MotionFinish、自然 SafetyUpdate 释放、RearmCompleted 顺序；复核本轮 session、DONE/result1、STOP mask15、新鲜四轮零速与既有故障锁存，成功才清理单会话状态/token，不清全局故障。
- 当前隔离树构建日志为 Integrated 0错误/4警告、Offline 0错误/3警告。三条为 `lift_ruler_adapter.c:124/136/184` 不可达，Integrated 另有历史 `source_prepare.inc:229` 不可达。早先未激活 Tune 的成功日志及其 AXF 不能作为 Tune 候选通过依据。

## 最终放行前需修复

1. 固件 `app_serial_runtime.c` 在精确处理 `TUNE?` 前拒绝 remote_state=1/2 的所有 TUNE，而 SerialDriver 在运行态查询锁定值，必然被拒绝并停止本趟。应在 freshness 校验后先允许精确只读查询，SET 保持运行锁定；fake transport 必须匹配该合同。
2. `AppChassis_CanStep` 的 Tune 档仍进入普通非 Baseline40 分支，调用 StartupAxes_Service 并可能调用 VehicleArm_Service。应复用 Baseline40 的 only-Combined 分支于 Tune 档；默认 Tune=0 分支保持原行为。

上述修复后需复跑受影响 host 测试、刷新隔离候选源码/构建身份清单并完成两目标编译；最终审查追加在本文件，不使用旧哈希替代新候选。

## 最小修复复审

- 已核 `app_serial_runtime.c`：freshness 校验后先处理精确 `TUNE?`，故 ARM/运行/重开等待期间的只读参数查询可受理；SET 仍在 remote_state1/2 或 rearm pending 时拒绝，staged/locked 不被改动。TQ1 不写共享 TMQ freshness/tick。
- 已核 `app_chassis_service.c`：`APP_BASELINE40_ACTIVE || APP_TURN_TUNE_ACTIVE` 共同走 only-Combined 分支，Tune 档不运行 StartupAxes_Service、VehicleArm_Service 或 DM 模块服务；Tune=0 时保持原有 Baseline40/默认分支。
- 已独立实际运行更新后的 17 项 host fake tests，全部通过（包含只读查询先于写锁的源序检查、ARM/运行/rearm pending 查询与拒绝 SET 的交互反例、已有串口异常和终端证据反例）。这属于假传输/代码验证，不能替代板端执行。
- 已核最新候选双目标日志 0错误/4警告与0错误/3警告，不再使用早先 feature-off 0/1 与0/0的构建结论。待最终同步后应以刷新清单和日志/AXF哈希为准。
- 另已告知主协调者：保留 MISSION 宏供编译依赖时，TaskB 的 `AppZone2_DisplayTaskCode()` 也应排除 Tune 分支，以兑现单转向运行隔离；该调用仅为显示，不是车辆动作证据。

## 范围与未闭环

规则事实 R 核对 RUN-01、FIELD-06、PWR-01；工程 E 为 MOT-02、RUN-06 与本轮调参/单趟复用安排。Q FIELD-05、OBS-03、QR-04 保持待技术答疑确认。普通非零 Heading 准备态旧 `*10` 校验缺陷仅记录，当前 TurnBrake 零速准备路径不经该非零问题，本轮未修。

软件验证不证明板载镜像、现场空间、驱动当前内部配置、物理停稳、重复精度或 1.5 秒多完整转向可达；未下载、复位或发车。

## 协调者最终软件验收结论（2026-11-28）

- 复核 `software_receipt.json`：候选源码、参数、工程、四份隔离构建日志及 AXF 哈希已绑定；候选 Integrated 为 0 错误/4 警告，Offline 为 0 错误/3 警告；默认无雷达副本分别为 0 错误/1 警告和 0 错误/0 警告。主工程两个 AXF 构建前后哈希不变。
- 复核最终 17 项 host fake transport/源码合同测试，结果为 17/17 通过；复核 MATLAB R2020a 尾段整数 RPM 影子检查通过。测试和 MATLAB 证据均不等同于板端或实车验收。
- 当前软件准备可放行到“现场单趟调参前”阶段：默认无雷达配置未打开，调参档与默认档隔离，运行中仅允许只读查询，参数写入受锁定，结束条件保留后端 DONE、四轮 STOP ACK、新鲜零反馈和无故障检查。
- 未访问硬件、未开串口、未下载、未复位、未发车。旋转曲线、准备/稳定/停车等待仍未优化，整段 1.5 秒多尚未完成或证明可达；现场运行必须另行核对 COM、空间、载物和断电条件，并一次只授权一趟。

协调者结论：**PASS（软件准备）；硬件/实车验收：NOT RUN。独立审查者最终复核待完成。**

## 接续测试1最终独立复核（2026-11-28）

- GPT-6.1-sol high 只读独立复核最终工作树并实际重跑：18/18 host fake transport/源码合同测试通过。START写入前标记started的修复可覆盖“设备可能已接受START、write随后抛错”的路径；故障注入确认尝试STOP且不REARM、不进入下一参数档。无新增可行动逻辑问题；尝试STOP不代表实机已停。
- 独立核对当前源码/候选、四份构建日志与AXF、host回执及默认宏矩阵SHA通过。仍复用此前隔离构建，未重新构建或访问硬件。主协调者另核默认副本源码/配置/工程和已暂存固件字节一致。
- 独审发现MATLAB依赖的一份CW原始输入未跟踪；其实际SHA与tail_shadow.json一致，本次仅补入 `_speed_upgrade_work_20261125/turn_cw_live_20261127/run_20261127_135405_666908.jsonl`。CCW输入此前已跟踪。补齐后重放输入依赖闭环。
- 最终结论：PASS（软件逻辑与本次交付依赖）；硬件/实车：NOT RUN。V/A/J和准备/稳定/停车等待未优化，整段1.5秒多目标仍未完成。R/E/Q及既有未闭环项沿用上文。

## 2026-11-29 COM17旧TMQ拒绝后续主机侧修复

- 首次在线`TUNE?`使用TMQ token `(894,89310)`；下一状态已跳到`(1465,146410)`，固件返回`remote_result=5`并递增拒绝计数。该只读查询未改P/D；没有ARM/START或车体动作。
- 主机工具现在检查相邻TMQ设备序号差1–5、设备tick差1–499；同一接收块内被较新状态取代的旧帧会跳过。首次HWT `source_valid=0`只允许待机预热最多5秒，其他故障仍立即拒绝。
- fake transport回归22/22通过，dry-run确认首候选仍为CW PLAN21、P2000、D300且不打开串口。现场旧`remote_result=5`仍须在后续授权的新现场会话中清除并重新预检；本轮未复位、未重试、未运动。
- 本节由主协调者根据现场原始日志补充，尚非独立复核；不改变此前软件/实车证据边界。
- 后续复位后单独重开调参进程，仍在PLAN21/TUNE2000后触发两次freshness拒绝，未发送D/ARM/START。根因是按相邻帧连续性无法排除重开会话后“局部连续、整体过期”的流。
- 第二阶段主机修复把TQ1身份/计划/暂存与锁存P/D范围回读加入调参进程同一COM会话，查询拒绝或不匹配时阻止所有PLAN/P/D写入；同会话预检和拒绝故障注入测试通过，fake transport总计24项通过。代码/测试本地提交`a7ff3547`；未再次连接硬件。
- 后续日志显示COM17一次接收块中5帧旧TMQ共享同一host_monotonic，设备重启后的新流随后出现序号/tick回退。第三阶段主机修复新增5帧、至少400ms稳定窗口，在旧帧突发后等待到新流稳定再发TUNE?；精确故障注入覆盖此恢复顺序。fake transport共25项通过，第三阶段代码/测试提交`5706df64`；无ARM/START或现场旋转。
- 其后一次稳定窗现场验证通过TQ1/profile预检并接受PLAN、P/D同值、ARM/START，但约1.2秒后HF3 trip=1；HWT新鲜且传感器串口错误为0，backend未报告进入active/RUN，轮速反馈保持0。后续backend_cause9与STOP mask0是trip后的停止状态。HF3首因对应HeadingRuntime cancel request；PC13路径存在，但实际触发源未证实。现场首次启动结果为FAULT/NOT ACCEPTED；未重试。
