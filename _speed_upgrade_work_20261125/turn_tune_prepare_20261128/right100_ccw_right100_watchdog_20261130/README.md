# 三段联跑 IWDG 复位诊断版

打开同目录独立 Keil 工程，选 Vehicle_Integrated。基于 fe400cd6 的联跑航向阈值修复版。Integrated AXF SHA-256 0f9a1cc801fbecfbd14f0f1c8e03b5337b7fcaf85f6785c82896ed4835e84350。

上一趟在串口收到了三条 F407 FreeRTOS READY，板载 Flash 与航向阈值修复版一致。最后一次复位标志 0x24000000，IWDG=1，复位后阶段和按键计数清零，未能确认喂狗前的故障环节。

Safety_Update 每 20 ms 在任务心跳检查后和喂狗判定前各记录一次。保留最近心跳时间与超时掩码、安全状态和故障、CAN 自检和任务计数、VM 请求、底盘状态、联跑阶段和故障、喂狗计数。记录位于 STM32F407 备份 SRAM 0x40024000。两个槽轮换，写入完成后才提交标记，启动时校验并导出上次有效样本。同时锁存自本轮供电以来首个有记录的 IWDG 复位，便于连续重启后追首因。POR 或 BOR 启动会使旧证据失效。

g_watchdog_reset_evidence 在启动后供只读探针读取。若再次重启，保持供电和探针连接。使用此目录的 read_watchdog_reset.py 并指定探针 UID 与新输出目录。脚本逐段验证板载 Flash 后双读证据。checkpoint=1 表示已检查心跳、尚未完成本轮监督处理，checkpoint=2 表示已到达喂狗判定。样本时间代表最近一次记录，若安全任务本身卡住，样本会停在卡住前。原喂狗条件、VM、CAN、轨迹和控制参数沿用。

ARM 离线 15 项通过，覆盖 校验和错误、写入中断、重复 IWDG 和 POR/BOR。宿主读取器通过合成记录及双目标 ELF 的 188 字节布局核对。Keil Integrated 零错误、1 条既有警告，Offline 零错误零警告。本次仅增加观测，未运行车辆 MATLAB 模型，未下载、未触发板上复位或发车。真实硬件保留和三段联跑均待验证。

R RUN-01/04/07、FIELD-06、PWR-01。E LOC-07、MOT-04、RUN-06。Q FIELD-05、OBS-03、QR-04 待技术答疑确认。
