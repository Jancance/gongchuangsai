# V1.19.10 原料首件稳定500ms

打开handoff/firmware_noradar_v1.19.10/gongxun-f407.uvprojx，正式目标Vehicle_Integrated，离线Vehicle_Offline，Flash0x08000000。用户2026-11-30明确选择500ms。V1.19.9源码及原产物2012个文件SHA256保持。无ZIP。

## 修改范围

MCU仅USER/vehicle_parameters.h增加SOURCE_FIRST_PICK_STABLE_MS=500U，并在CHASSIS/USER/source_mcu_cycle.inc原首件gate1使用它，替代1000U。香橙派本地候选仅source_pickup_window.py：首件稳定500ms及release_reason/ready标签同步。

两帧新鲜目标、停转1500ms截止、蜂鸣前已观测30度旁路、后续件原两帧放行、夹紧100ms、槽盘松爪200ms、机械臂轨迹/几何释放及健康停止均保留。原source_mcu_cycle.inc混合换行及中文原字节保留。V1.13跑图、停车后交视觉、±2度、30mm/s修正和V1.19.9停稳航向再回修逐字节保持。

必须两端同步：只烧录MCU，香橙派仍1000ms就不会提前发首件候选。Pi候选handoff/pi_source_stable500_v1.19.10/source_pickup_window.py；目标/home/orangepi/vision_tools/fullmap60_stablegui_20261121/source_pickup_window.py。当前只提供本地文件，未部署或重启服务。原SHA256 9f30fefc8f2a6728d97f9ec74d9a54e84d47cb2b5324363b30a2ccd00e6d383e；候选aa0aaaef353d29dbe5218bd117c04a3fe9d98dee2274100be31e3e8fee03a4ed。明确授权部署后，先核原hash、备份再更新此文件，不写其它阈值或配置。

## 依据与验证

V1.19.9实测完整轮238.209秒。同轮Pi日志显示，首件1000ms连续稳定被单帧全漏检打断，超过1500ms截止后等下一次转动/停稳。离线复现原触发frame32166/33960；本机MATLAB前置回放4个门限×2个窗口，500ms分别可提前6.772/0.472秒、合计7.244秒。这只是原画面的触发提前量，不保证新实车整轮省7.244秒或进3分钟；提前动作会改变后续画面/转盘相位。

真实MCU SC_FirstGateValid14项边界、实际Pi SourcePickupWindow7场景（500ms首件、后续不加等待、漏检重计时、运动拒绝、过期捕获拒绝、旧停转锁存、原30度旁路）通过。正式/Offline完整Rebuild均0错误0警告，236个工程源引用均在新目录；AXF-DWARF、BIN和监视341符号/56块/4136字节离线核验通过，无目标访问。

正式BIN：228524字节，SHA256 391437acabd828a73f9fca7f21eae6f0ed66e5aceaf3fdb891dedc42e854987f。源码/产物绑定见v1.19.10-delivery.json。离线产物不能用于实车。

## 状态及未闭环

仅本地完成，未烧录/部署Pi/重启视觉，未发运动/停止/复位、未提交推送。最后板端实测仍V1.19.9整轮238.209秒。新500ms带料、稳定性和整轮时间待验。单帧漏检原因先原图/阈值/ROI核对，不直接改算法。导航推算越点49.537/58.376mm的制动初因未锁定，本版未改导航。

核R RUN-01/02/03/04/07、FIELD-06、PWR-01、MECH-01/02；E SRC-04、CAL-05、MOT-02/03、RUN-06、MECH-06。官方Q保持待技术答疑确认。175秒为工程预算，不是性能验收。当前环境不能按阶段切换指定模型，未宣称切换。Git无提交/origin，未fetch/合并/上传；以用户选定的工作区V1.19.9冻结版为基线。


## 2026-11-30 已授权部署与实车待机核验

用户明确授权部署Pi一个文件并确认车辆停稳/未运行任务。部署前原hash9f30fefc…一致，原文件备份至/home/orangepi/.local/state/full-map-vision/backups/v11910-source-stable500-20261130-075137-529521443，仅替换source_pickup_window.py，候选SHA256 aa0aaaef353d29dbe5218bd117c04a3fe9d98dee2274100be31e3e8fee03a4ed。18项其它代码/配置与服务文件hash保持（以pi-deployment.json完整列表为准）；服务主PID2209→3900，运行active/running、NRestarts0；两秒帧3014→3068，视频单占用3909、串口单占用3900。未由部署脚本开串口/摄像头或发运动，服务沿用现有采帧/观察协议。核验实际stable_ms比较值500，不误把秒转毫秒常量1000当首件门。

用户自行烧录STM32；之后全Flash228524字节匹配V1.19.10 SHA256 391437acabd828a73f9fca7f21eae6f0ed66e5aceaf3fdb891dedc42e854987f。2026-11-30 07:59:47启动只读watch日志run-20261130-075947-588265.jsonl，key0/zone0/fault0，2.188秒12样本稳定待机后通知用户短按一次PC13。助手没有烧录/复位/暂停/发按键或运动，未自动发车。此前部署前板端核验未匹配，不能将那一时刻的未知镜像当当前版本；本次用户烧录后已全读回确认。
