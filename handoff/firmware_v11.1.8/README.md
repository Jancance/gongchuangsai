## 2026-12-16 V11.1.8 原料回升起点容差及抓放判据回退（E）

基于本地 V11.1.7，旧源码和双目标 AXF、BIN 已保留。烧录工程 handoff/firmware_v11.1.8/3.stm32f407工程/gongxun-f407.uvprojx，实车选择 Vehicle_Integrated。香橙派沿用 V11.1.6。未上传、未烧录、未部署、未实车验证。

按用户决定，仅原料区抓取后带料回升时，相对本次回升准备位置向下的容差由 2 mm 改为 10 mm。回升目标端仍为 2 mm，原料下降原有深端容差 10 mm，未改变行程目标、速度或其他工位的容差。起点可能已低于名义取料深度，两个阶段的偏差可能叠加。需在实车验证最低点、回升是否顺畅及机械净空。

槽盘取料闭爪、粗加工首件和后两件回取、回盘松爪均恢复 V11.1.5 的原判据。取消最多提前 20 ms 闭爪和额外抓前 50 ms，保留闭爪后 100 ms。保留伸缩单组确认、视觉 5 秒与精调 10 px、同向平滑、回盘满足条件时跳过重复转臂、码垛 X/Z 同步启动及回升 40 mm 后转臂。原有停止、故障中止和驱动异常处理保留。

实现前 MATLAB preflight.m 回放 tmp/run-20261216-092516-766411.jsonl 的节点 5 首故障，回升准备位置 4185.93°，反馈 4306.45°，下移折算 2.67822 mm。新判定接受该样本，未证明实物下冲已消除。见 preflight.log。check.py 对比 V11.1.5 关键函数及状态分支字节，执行新旧 C 位置判定，覆盖原始故障、正反方向、起点 10.00/10.01 mm、终点 2.00/2.01 mm、其他命令及下降。见 check.log。2157 个工程文件中仅 integration10_complete.inc、stage3_cycle.inc、vehicle_source_parallel.inc、vehicle_parameters.h 变化，保留编码和 CRLF。

Keil 两目标重建均 0 错误 0 警告，BIN 与 AXF 加载段一致。见 build-Vehicle_Integrated.log、build-Vehicle_Offline.log 和 SHA256.txt。
Vehicle_Integrated-v11.1.8.bin 320832 字节，SHA256 0e6dc8db15e7207e7289c289639059aa7de4b79f3df73bfa6664ea08cd24f4f3。
Vehicle_Offline-v11.1.8.bin 136684 字节，SHA256 c6db93645b528e80b3f10db39a26d37795606282e8c496a5cf934bb15106baa7。

已核对 R RUN-01、PWR-01，E FIELD-08、LOC-07、VIS-10、VIS-15、CAL-02。Q OBS-03、QR-04 待技术答疑确认。用户自行烧录并通知后再核验镜像和地图、建立只读监视。重点验证原料回升最低点、粗加工三件抓取及回盘松爪，实车验收未闭环。
