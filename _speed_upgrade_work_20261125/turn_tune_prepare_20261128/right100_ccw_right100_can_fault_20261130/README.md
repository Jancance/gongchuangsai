# 三段联跑 CAN 数据保护首故障诊断版

打开本目录内的独立 Keil 工程，选择 Vehicle_Integrated。Integrated AXF SHA-256 8b2f2719a67053f0348027e151c7c418a8f7757ade1120a678aa7e9fd4694961。

上一轮只读核对板载 Flash 228304 字节与 2018680d 诊断版一致。两个保留样本均为旋转阶段，IWDG 标志置位，安全故障 0x20 且三任务心跳正常。记录为复位前末状态，尚不能区分单个节点状态时间过期与底盘状态通道先禁用。

本版在 0x20 首次置位的分支记录判定时刻、VM 请求计时起点、保护原因、缺失节点、上报启用标志、有效和新鲜掩码、四轮状态帧时间。底盘 active/state/cause/cut_vm 和联跑阶段与 CAN 状态在同一个临界区取样。原安全判定、停车、喂狗和运动控制保持。

启动后可用 read_watchdog_reset.py 按精确 AXF 验证并读取两份记录。can_data_fault.reason=1 表示 CAN 状态通道在保护判定中为禁用。reason=2 表示通道启用时至少一个节点未满足新鲜或上电后数据要求。通过 bad_nodes、valid_mask、fresh_mask、qualified_mask 和四轮状态时间进一步区分。can_data_fault 是最近一笔 0x20 的独立快照，IWDG 和普通复位保留，POR/BOR 清除。它与最后一次复位可以来自不同轮启动。

ARM 25 项通过，覆盖 CAN 快照轮次保留、损坏拒绝和 BOR 清除。宿主解码和双目标 AXF 布局已核对，Keil 双目标零错误，Integrated 1 条既有警告。只增加故障观测，无需运动仿真，未下载或发车。板端记录及三段联跑待复测。复测若再重启，保持供电和探针连接以便读回。

R RUN-01/04/07、FIELD-06、PWR-01。E LOC-07、MOT-04、RUN-06。Q FIELD-05、OBS-03、QR-04 待技术答疑确认。
