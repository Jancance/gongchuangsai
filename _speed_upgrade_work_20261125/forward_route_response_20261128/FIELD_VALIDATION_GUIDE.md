# 前进航向修正实车 A/B 验证包（2026-11-28）

## 候选与身份

- **reference10**：隔离 Field2 前进单趟镜像，P=2.75、D=0.25、角速度滤波80ms、修正变化率10RPM/s。
- **candidate20**：相同 Field2/前进速度表/P/D/滤波/末段轮速额度，仅把修正变化率改为20RPM/s。
- 候选文件：`verification_20261128_123415/delivery/reference10.axf`，SHA256 `55a073ec12ef46fb226edeacc33441fca3eac66083a07b7f00ab14284ef28699`；`verification_20261128_123415/delivery/candidate20.axf`，SHA256 `5bc9df20c9be86d0b164dc3c430932cd8721bdbd4f613fcd34739c94b466b90a`。
- 可重建工程副本：分别打开 `verification_20261128_123415/reference10/project/gongxun-f407.uvprojx` 或 `verification_20261128_123415/candidate20/project/gongxun-f407.uvprojx`，仅构建 `Vehicle_Integrated`。这两个副本将 Field2、前进 mode2/direction0、Integrated=0、Stage1=0 和宏1/2写在隔离工程内；主工程默认无雷达配置保持Field0、SpeedTrial160关闭、Integrated=1。
- 车端 `T160_CTRL` 身份行在整趟停止后导出，含档位、slew、锁存目标航向、P/D千分位和滤波常数80ms。先检查它与本次所烧版本相符，再使用日志评估。

## 一次对照步骤

1. 由用户先确认实际无线串口链路、板上当前镜像、载物与场地。固定起点、朝向、载荷、地面和测量基准，留出完整前进行程及停车余量，并保证可随时切断车辆电源。
2. 烧录 reference10，开串口原始记录；PC13按一次，只执行一趟。保存 `T160_BEGIN/CTRL/C/W/H/I/END` 全部输出及车体中心的前进距离、末端横向偏移。成功后第二次按PC13释放VM。
3. 烧录 candidate20，在相同条件下只运行一趟并保存同样数据。首趟出现故障或日志身份、记录计数不符时停止，不自动重试或继续下一趟。
4. 对比两趟过程最大航向误差和时刻、末端误差、逐批轮速修正、四轮反馈和地面侧偏。HWT及轮反馈采样异步，CAN ACK不代表电机物理响应；分别报告直接尺量与日志推算。

这是一组**候选实车对照**，尚无下载或实车结果。MATLAB R2020a 234项检查、3种ARM回放和4个隔离构建通过，只证明固定输入命令边界与软件产物，不证明走直改善。`source_prepare.inc(229)`的一条不可达警告是既有项；Field2额外三条`lift_ruler_adapter.c`不可达警告对应被隔离的机构路径，均保留原日志。

## 已核需求与未闭环

R：`RUN-01/04/07`、`FIELD-06`、`PWR-01`；E：`LOC-02/07`、`MOT-02/04`、`RUN-06`、`CAL-02`；Q：`FIELD-05/OBS-03/QR-04`仍待技术答疑确认。未闭环：无线链路和当前板载镜像、实车动态/侧偏、完整装载车道包络及重复性。此次没有操作硬件。
