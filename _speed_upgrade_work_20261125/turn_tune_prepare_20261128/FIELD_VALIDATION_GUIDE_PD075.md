# 90°旋转 0.75 秒参考曲线与无线PD现场候选

日期：2026-11-29

## 下载文件

在隔离候选 Keil 工程的 `Vehicle_Integrated` target 下载：

`build_candidate/3.stm32f407工程/Objects/Vehicle_Integrated/Vehicle_Integrated.axf`

镜像 SHA256：`<see manifest.json>`。`Vehicle_Offline.axf` 是离线 target，不用于小车。正式主工程未修改为该配置，主工程仍使用原配置和原 AXF。

候选身份为 `TURN90PD2`。TQ1 回读应显示 Field3、Integrated0、Stage1=0、Test3、90°profile active、max RPM172、rpm-to-raw 1，并回读计划21、暂存/锁存P/D。旧的 `TURN90M1` 主机工具会拒绝新TQ1 schema。

## 曲线和调参边界

90°七段参考曲线为 V=190°/s、A=1000°/s²、J=12000°/s³，MATLAB理想参考用时0.74702秒。轮端命令限制172RPM，速度反馈门限220RPM，角速度输入范围±240°/s，末段仍保留0.8°角度窗、1°/s稳定门限、700ms连续稳定判定、raw角度越界故障和四轮停速确认。

在线指令通过CRC校验，`TUNE2000..TUNE3000`设置P，`TUNED0100..TUNED1000`设置D，`TUNE?`回读。P、D只能在待机或完成并确认停车后写入，START时同时锁存，运动过程中拒绝写入。D只作用于末段制动律，参考跟随段现保留P=4、D=0.3的既有系数。

MATLAB R2020a 在本车未拟合的一阶轮端模型中复核曲线和制动包络，90个方向/电机响应工况有62个达到停稳判据，28个触发角度越界停车，主要来自较慢轮端响应。成功工况的模拟至稳定时间仍为约2.7～5.0秒，另外还需停车确认和ARM→START耗时。**0.747秒指理想参考轨迹时间，不代表整趟实车旋转耗时。**模型及逐工况数据见`heading_turn_analysis_20261128/target075_envelope_sweep/`。

## 下载后操作

下载后告诉我“PD075已下载”。我会先被动核对TQ1身份、计划、VM/PE2、四轮零速和新鲜HWT数据，再从顺时针计划21、P=2.000、D=0.300基线单趟开始。每次只运行一趟，采完原始日志后再决定只改P或只改D。只要出现超调故障、数据陈旧、串口拒绝、VM/PE2未释放或四轮STOP/零速证据不齐，我会停止本批并保留首趟记录，不自动重发。

现场无线工具干跑示例：

```powershell
python 工创赛/scripts/p1_turn_pd_tune_dryrun.py --direction cw --tune-axis p --fixed-d 300 --start-index 0 --max-candidates 1
```

Codex执行实车串口时使用明确的COM端口和`--execute`。后续单项候选可用`--tune-axis p|d`、`--fixed-p`、`--fixed-d`和`--start-index`选择，每趟仍限制1次。

## 验证状态

- MATLAB曲线/闭环敏感性：R2020a运行通过，记录`heading_turn_analysis_20261128/turn_target075_envelope_sweep.m`及其输出。
- Host无线P/D协议：25项fake-transport测试全部通过，测试`工创赛/scripts/p1_offline_tests/test_turn_pd_tune_dryrun.py`。
- 2026-11-29 COM17预检发现首次`TUNE?`使用了缓存旧TMQ：token`(894,89310)`到达车端时设备已推进至约`(1465,146410)`，设备按freshness规则拒绝，主机记录`remote_result=5`。未写P/D、未ARM/START、未动车。
- 第一次修复只检查相邻帧连续性，未挡住两个旧帧后才到达的长间隔跳变。复位后只读预检通过，但调参进程重新打开COM17，又先后发出PLAN21和TUNE2000；设备因token过期两次拒绝，工具在D写入、ARM/START之前停止，没有旋转。
- 实测发现5条旧TMQ可在同一个Windows接收块内以相同主机时间成批到达，后面才出现序号倒退的当前启动流；只检相邻设备帧仍可能把旧批次当作当前状态。主机预检现要求至少5条连续TMQ且跨越400ms稳定窗口，任何序号/tick跳变都会重置窗口；同会话TQ1预检仍必须先通过，之后才能写参数或计划。25项fake-transport测试全部通过。
- 稳定窗口修复后的一次同会话基线已通过TQ1预检，发PLAN21、同值P2000/D300、ARM/START；约1.2秒后固件trip=1，未完成旋转。HF3首快照HWT有效且无UART错误；主机发STOP后终态backend inactive、四轮RPM反馈0，但STOP mask0，不能据此证明物理停稳。代码首故障映射到取消请求路径（包括PC13），触发来源未确认。原始日志`live_pd075_20261129/turn-tune-20261129-032158-771892/`。
- 本批当前停止，不自动重试；现场需先确认车体物理停稳及首故障前是否触发PC13。暂不进行下一趟或调P/D；90°实际旋转仍未验证通过。
- Keil隔离构建：Integrated 0错误0警告，Offline 0错误0警告。构建日志与AXF哈希见同目录`manifest_pd075.json`。
- 用户已于2026-11-29确认下载候选。两次现场会话均在运动前因旧token被拒绝；第二次只尝试PLAN21/TUNE2000，未发D/ARM/START，车体未旋转。第二次之后未复位。实车角速度、超调、位置偏差和停车时间仍待新的现场会话验证。

规则核对：R `RUN-01/04/07`、`FIELD-06`、`PWR-01`；E `MOT-02`、`RUN-06`；Q `FIELD-05`、`OBS-03`、`QR-04`待官方技术答疑。
