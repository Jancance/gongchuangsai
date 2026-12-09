# 前进正式控制函数固定输入命令影子（2026-11-28）

本机 MATLAB R2020a 实际执行，最终 Exit 0，234 项显式断言通过，证据 `matlab_final_pass.log`、`result.json`、`traces.json`。只比较 P=2.75、D=0.25、角速度滤波80ms不变时的10/20/40 RPM/s；没有车辆动力学或闭环模型，不能由命令变化推断走直改善、横向误差或新增益有效。

## 历史输入和调用假设

输入来自前进历史报告的 `result.json`，各趟自己的首非零TX为时间零点。采用每趟25批命令保存的 `decision_time_bracket_ms`，分别取早/中/晚（中点向下取整至整数ms），每次独立选择不晚于调用时刻的最新HWT角与角速度。未知真实调用时刻，三种时刻仅作该区间敏感性检查，不能声称精确回放了实际调度。角速度最大帧龄18ms；不混用不同趟绝对时间，也不插值使用未来帧。

模型以 `CHASSIS/USER/heading_controller.c` 的 HoldStepRoute 为逐句依据：首次20ms，后续unsigned elapsed，80ms低通，误差及rate双小阈值，20RPM全局cap，变化率，0.65 deci阈值、最多40次更新的0.1RPM滞回量化。单精度模拟C float；仅变化率参数可变。合成测试使用20ms调用；历史测试使用约80ms批次，不能把20ms源帧频率当成产品调用频率。

每批在API输出后保留 `min(20,min(base))` 轮端cap、原正负0.5整数舍入及前进轮端混合 `base+trim*[-1,+1,-1,+1]`。检查所有未量化内部变化率、命令范围、整数trim和非负无符号轮端。末批base cap0由外层裁剪到0，未把0传给要求正cap的API。

## 结果

中点假设下，25批平均绝对 `desired-internal` 命令差（RPM）：

| 趟次 | 10RPM/s | 20RPM/s | 40RPM/s |
|---|---:|---:|---:|
| 122813 | 0.749 | 0.391 | 0.068 |
| 123035 | 1.055 | 0.761 | 0.286 |
| 123312 | 1.364 | 0.904 | 0.254 |

20RPM/s中点假设API输出峰值7.3/9.4/10.4RPM；后续轮端cap分别另裁剪2/3/3批。早/晚取样同样通过命令边界检查，但数值随采样位置变化。该差值越小仅表示在给定历史误差和rate下更快接近期望命令，不是性能目标、稳定性证据或推荐40RPM/s的依据。

边界覆盖：dt=0/20/80/99/100ms，uint32 tick回绕，首次重置固定20ms，误差10度准入与越界拒绝、rate>2000拒绝、NaN/Inf cap拒绝、跨±180度符号、小误差/rate去抖、正负误差及回正、稳态20RPM饱和、量化上下阈值与保持。**MATLAB前置验证完成时的状态：**尚未修改产品源码/构建/Git；未连接串口、下载或发车。后续实施及最终验证状态见下文。

## 执行记录与局限

第一次 `matlab_run.log` 有用户prefs读权限警告，且模型使用加180再mod的写法引入小误差，导致0.3边界断言失败；已改为产品原有while wrap。第二次 `matlab_run_isolated.log` 的量化断言把小误差+零rate误当作非零命令，实际应被deadzone清零；已用error0.31与稳态D抵消正确构造测试。两次失败原日志保留，没有修改产品迎合测试。

后续仅在本任务MATLAB进程设置 `MATLAB_PREFDIR` 到任务目录 `matlab_prefs`，不修改用户MATLAB配置。工具缓存警告仍存在，但最终脚本完成、输出SHA及PASS、进程Exit0。`matlab_run_pass.log` 是早期每20ms HWT调用的120断言版本，已由批次版结果替代；`matlab_batch_pass.log` 为228断言版本；最终以234断言日志和当前model SHA为准。

输入SHA256：`75ee277ccf39ac7ccde6a2e0670cbef718ed1a7c135f062e5cb56246e12e1dfc`。产品函数源SHA256：`491bae2d7af65278a7e8928c6c67a57ef19b761848252653f89209413caff634`。模型自身SHA在 `result.json` 中。`traces.json` 保留全部输入时刻、角/rate源时间、内部值、期望值、滤波值、量化、轮端cap/整数trim/轮端结果。

R核对 RUN-01/04/07、FIELD-06、PWR-01；E核对 LOC-02/07、MOT-02/04、RUN-06、CAL-02。此为工程离线前置，无R规则修改。Q FIELD-05/OBS-03/QR-04仍待技术答疑确认。**MATLAB前置时的未闭环项**包括真实调度时刻、C编译/ARM回放数值等价、轮响应/滑移、实际闭环效果、板载版本/无线链路；前三项的软件验证状态见下文，实车项仍开放。

## 后续实施、构建与候选交付（2026-11-28）

在上述MATLAB结果由GPT-6.1-sol high独立复核通过后，已实施隔离前进单趟候选：默认宏0仍走旧专项PD，宏1调用正式HoldStepRoute 10RPM/s作同链参照，宏2仅把变化率改为20RPM/s。P=2.75、D=0.25、80ms滤波、基础速度表、末段minbase额度、取整和CAN停止路径保持。候选另接回真实的PC13→CAN owner→前置检查→单趟profile→停止后低优先级日志路径；恢复真实0x1A bounded轮参数读取，不使用stub。隔离Field2覆盖 Integrated=0、Stage1=0，主默认无雷达模式不变。

GPT-6.1-sol medium实际ARMCC/Unicorn回放：宏0/1/2各12轨迹、828步、848项检查，0失败；内部命令、量化与滤波同MATLAB的最大差为0。四个隔离构建均0错误：默认Integrated 1条既有`source_prepare.inc(229)`不可达警告、Offline 0警告；reference10和candidate20各有同一条source_prepare警告及3条被隔离机构`lift_ruler_adapter.c(124/136/184)`不可达警告，原始构建日志保留。

GPT-6.1-sol high最终独立复核通过：candidate20反汇编确认PC13 Key入口、CAN 10ms任务的CheckBeforeCan→ChassisAuto CAN step→Safety report→SpeedTrial_Step、TaskA低优先级日志出口，以及真实CAN1_ReadWheelOptionsBounded→CAN1_ExchangeSingleWindow路径。候选和参照工程配置、source hashes、AXF hashes核对一致；主工程三个AXF哈希前后不变。service.c与试验控制源按HEAD原有LF混合格式恢复；其他改动文件也保留各自原编码/换行。

reference10/candidate20 AXF与复建工程保存在`verification_20261128_123415/`；A/B单趟说明见同目录`FIELD_VALIDATION_GUIDE.md`。**尚未下载、复位、发车；实车效果未验证。**原先“产品代码尚未修改/无构建”的段落记录的是MATLAB前置完成时状态，当前实施结果以本节、verification manifest和最终交接为准。
