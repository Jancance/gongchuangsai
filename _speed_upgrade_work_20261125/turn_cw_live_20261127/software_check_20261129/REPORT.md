# TURN90PD2 D=0 / PC13 软件交付记录

2026-11-29完成隔离候选软件更新，等待独立源码复核。改动限于`build_candidate_keydiag_20261129/3.stm32f407工程`内的`app_input_runtime.c`、`app_motion_runtime.c`、`app_serial_internal.h`和`app_serial_runtime.c`。固件按PC13启动一次PLAN21 CW90；运行时PC13走现有安全取消/停车；成功后保持VM、电机使能和session供被动日志采集，第二次PC13只清VM请求并失能；完成保持期间安全/RTOS/CAN guard失效则撤销VM。KEY1保留原始键诊断并加start/abort/disable事件，pending队列在USART忙时重试。TURN1保存PC13 event tick与经过STOP状态验证后的done tick。

目标副本的`turn_brake.h`已接受D=0且大于1000仍回退300，staged/locked D均为0；比较基线`build_candidate`可看到100的下限被放到0。当前目标副本`TUNE?`只读，数字`TUNE`/`TUNED`写拒绝。KEY1请求字段已在按键状态改变后读取，取消帧反映新的request=2。

15项源码合同检查与被动解析器的CRC/32位回绕边界测试通过，命令和输出分别保存在`source_contract_check.py/.log`、`test_turn_monitor.py/.log`。Keil ARM Compiler 5.06 Integrated构建0错误4警告，Offline构建0错误3警告。Integrated的4条是`lift_ruler_adapter.c` 3条与`source_prepare.inc` 1条既有unreachable；Offline的3条是`lift_ruler_adapter.c`既有unreachable。最后一次构建发生在最终C源改动之后。

Integrated AXF SHA-256为`84067750a854836325fe9306761595776d680310795c9d6e60d0c206fa4e0bcc`。Offline AXF SHA-256为`554090c50c8a5d49e36817c30b40968db2f1e3679d9ea096d0e661b18df44f3d`。各源、工程、AXF和build log的完整SHA见同候选目录的`manifest_pc13_diagnostic.json`，源差异见`keydiag_pc13.patch`。

MATLAB R2020a已有D=0 P-first模型结果复用`heading_turn_analysis_20261128/target075_p_first_sweep/REPORT.md`。18个模型工况仅6个达到软件终态，首次到位1.79–2.04秒，所有工况均超过0.75秒；profile参考时长0.747秒不作为实测。该扫描仿真假设、软件终态与车体物理转动时间有明确区别。本轮未重跑MATLAB。

规则核对：R `RUN-01/04/07`、`FIELD-06`、`PWR-01`；E `MOT-02`、`RUN-06`；Q `FIELD-05`、`OBS-03`、`QR-04`仍待技术答疑。现场monitor命令为`p1_serial_motion.py --action monitor --port COM17 --mode 3`，本轮未启动monitor，未开COM17、未发TX、未下载、未复位、未实测、未提交或推送。750ms只作为后续实测目标。
