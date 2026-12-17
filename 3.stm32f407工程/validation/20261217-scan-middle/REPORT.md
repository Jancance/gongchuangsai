# 2026-12-17 主工程扫码绝对坐标与中靶放置补偿

已在唯一日常入口 `D:/Desktop/工创赛/3.stm32f407工程/gongxun-f407.uvprojx` 完成本轮修改与 Vehicle_Integrated 重编；未烧录、连板、实车动作、提交或推送。协调者另安排独立审查。

## 基线和范围

- 本地 main，HEAD `52cab296`，相对本地 origin/main ahead 2；本轮按本地任务范围未 fetch。前一提交 `ee2d5efc` 将 V12.2.9 源码同步到根工程。
- V12.2.9 相对 V12.2.8 的 58°夹紧、粗加工按环位引用暂存深度、码垛共用原料 HSV 保留；既有 V11.1.14 初始回零、can_guard_ready 宽限和 HWT101 校准保留。Pi 配套变更只有既有 stack_top.py，本轮不改 Pi。
- 预先存在的 gongxun-f407.uvprojx、粗加工区/rough_console.py、舵机调节/ServoAdjust.uvprojx 改动保留。工程文件本轮前后 SHA256 均为 `a70a9084bce7f433c848230c6b5f1f81c7101f2b742b083a74cd43ca72e8fee8`。
- 不操作暂停三靶示教、不操作 source-final-visual 工作树、不移植其他分支。只改下列五个产品文件，另在本目录保存验证和镜像。根交接文档由协调者合并更新。

## 修改位置和行为

| 文件 | 行 | 内容 |
| --- | --- | --- |
| CHASSIS/USER/vehicle_tuning.h | 26 | FIELD_SCAN_X_MM=1200、FIELD_SCAN_Y_MM=350，Stage1 前进量从绝对坐标派生为20cm；对应注释同步 |
| CHASSIS/USER/zone2_nav_path.h | 69 | ZONE2_QR_Y_MM 引用 FIELD_SCAN_Y_MM，消除另一套扫码Y常量 |
| CHASSIS/USER/zone2_nav_path.c | 401 | PrepareQr 不再按 cell7 占用情况选择另一扫码坐标 |
| CHASSIS/USER/zone2_nav_path.c | 435 | 格中心恢复入口侧向离站时，用扫码侧方160mm的两个局部引导点提前完成转弯，扫码点处保持直线切向 |
| CHASSIS/USER/zone2_nav_path.c | 444 | 保留原扫码前(1200,240)暂存节点，删除对角捷径，避免起点2曲线在扫码点切角 |
| CHASSIS/USER/stage3_cycle.inc | 257 | S3_PlaceTarget 只派生物理环号2、正式模块、mode!=2的放置坐标 |
| CHASSIS/USER/stage3_cycle.inc | 312、482 | 原坐标和补偿后坐标均受原范围检查；锁存独立放置数组 |
| CHASSIS/USER/stage3_cycle.inc | 1173、1180、1186 | 快速搬运和普通放置使用放置数组；回抓继续使用原数组 |
| CHASSIS/USER/integration10_complete.inc | 847、922 | 快速搬运准入精确匹配补偿后角度，后续X/Z放置事务使用补偿后X |

原编码按字节保留，原CRLF及既有混合LF数量保持；详见 source_manifest.json。完整产品差异见 source.diff。未改全局平滑、速度/加速度/jerk限制、停止与重试条件、故障门槛和通用零位。

## 扫码调用链、运行期覆盖与停车语义

Vehicle_Integrated 实际宏为 APP_ZONE2_RADAR_NAV_ENABLE=1、APP_ZONE2_LOCAL_ASTAR=1、APP_ZONE2_MISSION_ENABLE=1、APP_ZONE2_CHASSIS_ONLY=0、APP_MOTOR_OFFLINE_ONLY=0；vehicle_parameters.h 中 VEHICLE_RADAR_SCAN_ENABLE=0，当前实际使用手工地图和 V9_Path/Pi 路径，APP_ZONE2_RADAR_NAV_ENABLE 表示共用路径接口，不能解释为本轮实际启用雷达扫描。测试从当前 uvprojx 直接提取 includes/defines。

`Zone2NavPath_Station(2)` 和 `FieldMap_Stage1` 读取同一绝对坐标。`Zone2NavSchedule_Poll` 锁定起点，使用实际观测位置作为起点，普通目标来自 Station；扫码路径由 PrepareQr 拼接，扫码坐标直接写入地图参考，不再按起点/障碍改变。原料站X覆盖只影响 2→14 的原料终点，不覆盖扫码点。固定路线表中旧(1200,300)位于首尾模板，prepare_local 用实际起点和 Station终点替换，不是本轮有效扫码目标，因此未扫改冻结模板。

`Zone2NavSchedule_RetryQr` 在首轮到达原料站且缺码后，仅一次从 route.reference.points[qr_edge] 保存扫码返回目标；返回期间不被 Station 普通目标覆盖。回退 prepare_direct_qr 继续引用已保存扫码节点；可能将原有路线置为停车，但不更改该节点坐标。源码未发现针对扫码终点的另一套运行期毫米修正或视觉重写。

原设计的折返 qr_stop、已有直接回退和扫码返回保留停车；连续通过仍连续通过，没有新增强制停车。地图目标不再因 cell7 占用变化，路线形状、进出方向、既有停车与几何回退仍可随实际路径变化。

| 初始示例 | 扫码语义 | 过点前1ms | 精确过点 | 过点后1ms | 入/出切向速度 |
| --- | --- | --- | --- | --- | --- |
| 起点1、未阻塞 | 原折返停车 | (1200,350) | (1200,350) | (1200,350) | 0 / 0 mm/s |
| 起点1、cell7阻塞 | 原折返停车 | (1200.00012,349.99997) | (1200,350) | (1200,350) | 0 / 0 mm/s |
| 起点2、未阻塞 | 连续纵向通过 | (1200,349.600006) | (1200,350) | (1200,350.399994) | 400 / 400 mm/s |
| 起点2、cell7阻塞 | 连续横向通过 | (1199.599976,350) | (1200,350) | (1200.400024,350) | 400 / 400 mm/s |

以上四组实际运动参考均精确包含扫码坐标；0错0警告构建使用同一产品源。四组扫描轨迹的扫掠诊断回退 mask 均为0，未依靠既有“只记录扫掠失败”的回退放行。按10ms网格采样最近距离依次为0、0、0.399994、0.800049mm；按实际80ms批次网格采样最近距离为0、0、7.600006、12.800049mm。离散批次不必恰好落在连续过点时刻，这些数值不是车辆停位误差。

旧 startup=0 格中心恢复入口另覆盖两个起点×正常/侧向离站，共四组。均精确过点，入出400mm/s，扫掠诊断回退mask0。侧向离站保留原先在(2050,300)的后续停车；修改前后节段数均为2，正常离站均为1，没有新增停车。修改前对照数据见 baseline-resume.json，当前结果见 arm/result.json。

实车停位仍受里程计/航向误差、轮滑和机构偏置影响。当前导航位置预算/容差5mm、节段位置窗2.5mm、停止速度门槛2mm/s、停止角速度1.5°/s均保留。模型点精确不等于真实车体中心精确，实际二维码扫读与净空尚待现场验证。

## 中靶补偿与回抓影响

图1约定车在右、臂向左伸，要求局部向左5mm/向上10mm。有效伸缩正方向为 STARTUP_EXTENSION_EXTEND_SIGN=+1；VEHICLE_EXTENSION_PULSES_PER_MM=315.5，实际换算 `315.5*360/3200=35.49375`电机度/mm。DM逻辑角逆时针为正（HARDWARE/DM_CAN2/dm_can2.h:40）；向画面左伸时减角对应画面向上。

未查到比旧尺量更准确的当前回零臂长标定。沿用历史用户尺量轴心到TCP255mm、实际伸出94mm，推得候选回零半径R=161mm；该值仍不是本轮实物重标。

`dX=hypot(161+5,10)-161=5.3009320479mm`，`dYaw=-atan2(10,166)=-3.4473868519°`，对应电机增量188.1499568751°。几何反算分别回到(166,10)，MATLAB残差<1e-10mm；ARM float反算检查<0.0001mm。

| 场景 | 原角度/X | 放置角度/X | 回抓角度/X |
| --- | --- | --- | --- |
| 两轮粗加工物理环号2 | 180° / 0mm | 176.552613° / 5.300932mm | 180° / 0mm，保持原值 |
| 暂存平放物理环号2 | 180.55° / 0mm | 177.102613° / 5.300932mm | 保持原值 |
| 上层码垛、左右环、独立示教 | 原值 | 原值 | 原值 |

实体环号由 s3_positions[item]-1 得到，不按第几件判断。region_dispatch.inc:199-204 将粗加工/暂存平放/上层码垛分别绑定到mode1/0/2。放置锁存数组独立于回抓数组；阶段17开始的整个回抓区与修改前逐字节一致，it_stage3_ring_grip 使用原命令目标。观察、取槽、Z、归零参考均未改。

快速路径 phase7 抬升/回缩后转到补偿角，VSP_CarryService 仍需原X/Z阶段完成和 CarryYawReady，才发下一段放置X/Z；普通路径 phase8 仍受原顶部/回缩准入。放置后原回缩、抬升、EmptyHandoff、StorageExit、回抓门禁保留。代码检查未引入新的带料低位转向或绕过门槛；原有动作重叠仍存在，软件不能证明实物干涉和净距。

现有普通伸缩到位窗5mm、搬运yaw窗3°等未放宽。补偿幅度与这些窗口同量级，因此最终物理收益必须通过同条件实测确认。保留回抓原坐标意味着真实物料若随新放置目标移位，回抓成功率仍需现场观察，不声称本轮实测通过。

## 验证、镜像和回退

- MATLAB R2020a：precheck.m 51项、precheck_through.m 16项、precheck_resume.m 8项，均先于对应实现且通过；日志分别见 matlab.log、matlab-through.log、matlab-resume.log。
- 当前 Integrated 宏 Cortex-M4 实码回放1061项通过，无硬件访问。测试实际 FieldMap、路径拼接、运动参考、schedule RetryQr 与过期/非停稳/错误session/重复重试拒绝；补偿使用从当前源码原样提取的 S3_PlaceTarget，覆盖run0..6、mode0..2、三个实体环。测试不模拟完整RTOS/CAN机械时序。
- 独立字节审计通过：原 uvprojx hash保持、原换行保持、回抓区保持、integration仅两处放置引用变化。diff-check 使用 cr-at-eol 识别已有CRLF，不为消除Git误报转换源码。
- 主工程 Vehicle_Integrated 最终完整重编：0错误0警告，Code302888、RO18312、RW7000、ZI187116；详见 keil-integrated-final.log。未构建/改动 Vehicle_Offline 产物。
- 最终镜像位于本目录 image/，AXF/BIN/HEX均从本轮主工程AXF产生，SHA256和字节数以 image_manifest.json 为准。工程 CreateHexFile=0，Objects目录可能有旧HEX，不应把该旧HEX当本轮产物。
- 回退：执行本目录 rollback.py，先核验五个产品文件仍与本轮最终hash一致才恢复 before/ 中的原字节，然后重新构建主工程；不恢复/覆盖uvprojx、不操作硬件、不执行Git reset。若已有后续修改，脚本拒绝恢复，应按 source.diff 手工回退本轮差异。
- 硬件与实车：本轮均未进行；保留此前队友第二轮粗加工故障8、约19.41°伸缩零位偏差、视觉浅蓝/绿色回归未闭环。不得将本报告的软件验证当作实车验收。

已核R：FIELD-01/02/06、QR-01/07、RUN-01/02/03、MECH-01/02。已核E：FIELD-03、LOC-02/03/05/06/07、CAL-02/05、RUN-05/06、MECH-06。本轮坐标、补偿和模型均为工程选择E，不改规则R；官方Q（含FIELD-05、QR-04）仍待技术答疑确认。待闭环：独立审查、当前161mm半径与装配核对、真实扫码效果/停位、两轮粗加工中靶和暂存平放/原回抓对照、干涉和实际车道净空。
