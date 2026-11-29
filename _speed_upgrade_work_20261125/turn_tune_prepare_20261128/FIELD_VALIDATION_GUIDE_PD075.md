# 90°旋转无线 P/D 单趟调参指南

日期：2026-11-29

## 候选镜像

本轮候选来自 `build_candidate_keydiag_20261129/3.stm32f407工程/` 的隔离 Keil 工程，使用 `Vehicle_Integrated` target。此 target 的候选宏为 Field3、Integrated=0、Stage1=0、Debug Test3；工程 target 名称不代表启用了正式整车集成模式。只把 `Objects/Vehicle_Integrated/Vehicle_Integrated.axf` 用于本旋转试验，Offline AXF 不下载。候选含 KEY1/CXL1 取消来源诊断、旋转无关雷达离场检查隔离，以及有界无线 P/D 写入；当前板上版本未知，不能沿用旧下载状态。

固件身份为 `TURN90PD2`，TQ1 应读回 Field3、Integrated0、Stage1=0、Test3、90° profile、max RPM172、rpm-to-raw 1、计划20/21和暂存/锁存 P/D。计划21为CW90，计划20为CCW90。

无线命令 `TUNE2000..TUNE3000` 改P，`TUNED0000..TUNED1000` 改D，`TUNE?` 只读回暂存与锁存值。参数仅在待机或已验证停车终态可写，START时一起锁存，运动期间拒绝写入。D仅作用于末段制动律；参考跟随段保持既有 P=4、D=0.3。

## 试验顺序和成功判据

用户要求从 D=0 开始调P，再固定合适P逐步调D。每次实车调用必须仅包含一个方向和一组参数；日志读完、比较并选出下一组后，才允许下一趟。主机工具的 live CLI 已限制为每次一个方向、一个候选；默认CW、P=2.000、D=0，默认dry-run且不打开串口。

0.75秒指标按**首次明显偏转到首次进入目标判据**计算。主机用HWT航向相对起始角变化至少0.5°标记明显转动；首次满足角度误差≤1°且角速度≤3°/s标记目标采样。另记录三帧稳定时间和软件终态时间，不能互相替代。若未满足目标判据、遥测缺帧或被故障停止，该趟不得作为完成时间通过。该指标仍须现场日志核验，编译或模型不能代替实测。

单趟示例（当前首个CW、P=2.000、D=0候选）：

```powershell
python 工创赛/scripts/p1_turn_pd_tune_dryrun.py --direction cw --tune-axis p --fixed-d 0 --start-index 0 --max-candidates 1
```

dry-run确认候选后，只有在用户明确准备好现场单趟时，才用显式COM端口加 `--execute --port COMx`。工具会在同一串口会话中完成新鲜TMQ稳定窗、TQ1身份/计划/P/D预检、写入候选、回读、ARM/START、日志采集和终态停车核验。出现取消、串口拒绝、陈旧遥测、参数锁存不符、超时、trip、STOP/零速证据缺失时停止该趟，不自动重试或进下一组；软件零速不替代现场物理停稳确认。

## 当前验证和边界

- 主机协议、测时、重复TMQ拒绝、失败后STOP确认（覆盖phase 3/4/5并绑定本趟ARM token）与live单趟限制 fake-transport 测试：34项通过。
- 源码合同检查：15/15通过，覆盖D=0暂存/锁存/制动输入、无线有界P/D写入、PC13单趟启动/取消和CXL1来源记录。
- MATLAB R2020a既有D=0/P优先扫参：18个未拟合轮端模型工况仅6个达到软件终态，首次目标时间约1.79–2.04秒，均未达到0.75秒。它只能说明模型下不能宣称达标；若现场仍明显顿挫或超时，需先依据实测区分速度曲线与末段P/D效果。
- 运行期间TMQ序号/tick不前进或不连续时立即失败并请求STOP；失败后继续监听，只有收到remote terminal、phase 3/4/5、STOP mask=15、后端inactive、四轮零反馈、本趟ARM token匹配且seq/tick晚于STOP前水位的帧，才报告软件停车确认。异常退出也会尽力STOP并等待确认。软件停车证据不代表车体物理停稳。
- 未达到750ms的候选标记为 `target_missed`，不作为达标候选推荐。
- 2026-11-29隔离候选全量Rebuild：Integrated 0错误/4警告，Offline 0错误/3警告；警告来自已有不可达代码。AXF哈希及本轮输出见 `build_candidate_keydiag_20261129/`。
- 新的KEY1/CXL1+D=0无线候选尚未下载或实车运行；0.75秒目标、偏航/侧移、超调、轮速响应和现场停稳均未验收。旧PD075日志是失败/诊断证据，不作为新候选基线。

需求核对：R `RUN-01/04/07`、`FIELD-06`、`PWR-01`；E `MOT-02`、`RUN-06`；Q `FIELD-05`、`OBS-03`、`QR-04`继续待官方技术答疑。
