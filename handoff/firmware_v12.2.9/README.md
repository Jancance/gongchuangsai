## 2026-12-17 V12.2.9 夹紧、平放深度与共用 HSV（E）

基于本地 handoff/firmware_v12.2.8，旧版 ZIP 及源码保留。工程 handoff/firmware_v12.2.9/3.stm32f407工程/gongxun-f407.uvprojx，选择 Vehicle_Integrated 后 Rebuild。Vehicle_Offline 仅离线。用户自行烧录 Vehicle_Integrated-v12.2.9.hex，SHA256 2942dbdb31af925ee67cd6826f06dd70a100f56fdc4c792cfb5f31660249621c。备用 BIN 地址 0x08000000，SHA256 01195ce0bb1d70235a26dfe79c0f15fc53cbd68b2e78f96588050749dcceed16，二选一。香橙派只变更 pi/stack_top.py，SHA256 3173b1269fb556cb683d1238c5189207493bda203892ff69c65cd7505f7e7f3b。香橙派已部署，STM32 已核验。实车在 6/8 段中止，详见 [运行记录](../../V12.2.9.md)。回退可使用 V12.2.8 对应端文件。

- 原料、槽盘、粗加工回取夹紧统一由 USER/vehicle_parameters.h 的 VEHICLE_GRIP_CLOSE_DEG 指定为 58°。启动 73°、预夹 78°、松爪与等待时间不变。
- 两轮粗加工放置按环号引用第一次暂存平放深度，400 虚拟脉冲/mm。1、2、3 号环由 158 mm 改为 161.250、163.738、163.438 mm。粗加工回取 160 mm 不变，第二次码垛仍比平放少下降 60 mm。旋转、伸缩及视觉净空策略未改。
- 码垛六色均使用原料配置中的原始 HSV 范围，移除浅蓝附加下限，不改变共享配置、圆拟合或精定位门槛。绿色原本已经共用。只烧录 STM32 不会更新香橙派。
- MATLAB pre1229 验证给定值、范围与环位组合。双目标 0 错误 0 警告。validation/check、scope、wire、verify1229 包含镜像、动作、净空、通信、Keil 对象和 HSV 范围检查。原 vision.py 回归失败记录保留，verify1229 逐张复核浅蓝旧图平移后仅 2/8 有顶面观测，绿色 9622 ROI 未通过。有效观测也不能等同最终锁定。旧图原件依赖本地 tmp/v122-stack-005553 与 tmp/v1225-050422-stack。建议在原料和码垛两种视角复核共享阈值。尚需实测夹持力、放置净距、回取、颜色识别和实际落点。

核对 R RUN-01/02、FIELD-06、MECH-01/02，E RUN-06、VIS-15、CAL-02，Q OBS-03 待技术答疑确认。未改规则。
