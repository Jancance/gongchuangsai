# 提速后电机速度单位核对（2026-11-28）

用户提醒提速时已修改电机配置。当前活动底盘源码与最新交接确认：`S_Vel_IS=Disable`、`ZDT_EMM_SPEED_INPUT_DIV10=0`、`ZDT_EMM_RPM_TO_RAW=1`，最终发送整数 RPM。没有连接串口重新读取本体配置，不把源码核对称为当前电机内部配置实读。

## 实际链路

`TurnBrake_Step` → `HeadingSession` → `app_heading_runtime` → `ChassisAuto_UpdateHeading` → 批边界 `Chassis_TurnBrakeCommands` → `Chassis_EncodeEmm` → `CAN1_SetEmmSpeedRaw` → `ZdtEmm_EncodeSpeed`。

- `CHASSIS/USER/zdt_emm_config.h:7–20`：当前整数输入配置。
- `CHASSIS/USER/turn_brake.h:77–80`：上游计算结果向下保留一位小数，再乘旋转方向；此处不是最终电机分辨率。
- `CHASSIS/USER/chassis_kinematics.c:127`：`raw=(uint16_t)(magnitude*ZDT_EMM_RPM_TO_RAW+0.5f)`；当前倍率1，因此0.3/0.4 RPM编码为0，0.5 RPM编码为1，负值通过方向位表达。
- `CHASSIS/USER/zdt_emm_protocol.h:12`：原样写入16位速度字段，无额外除10；同文件 `ZdtEmm_RpmDeci` 只是日志显示缩放。
- TMQ `correction_rpm` 来源为上游请求，不能直接当作最终CAN速度字段。旧的0.1 RPM注释、非活动同名文件或历史Enable记录不能替代活动实现。

## 对本轮诊断的影响

按当前编码投影到历史两趟TMQ，CW有8个非零上游样本编码为0（首末跨度701ms），CCW有7个（两段跨度100/402ms）。这些样本的角差约0.2–0.4°，已在现有0.8°稳定带内；不能据此认定整数编码是慢收敛的原因或必须提高P。历史板镜像未确认、遥测约100ms，这不是历史CAN实发字节的测量。

PID/控制系数可以保存千分位，但小数变化是否有效，要看最终整数轮速是否变化。新MATLAB前置与调参接口按该真实链路验证。

## 旁路发现，未改

`ChassisAuto_BeginPreparedHeading` 的准备态复核仍有旧的 `abs(command_rpm)*10`，与当前编码倍率不一致，会影响普通非零航向起始入口。PLAN20/21的TurnBrake以零开始，运行更新不经过该复核，所以该差异不能解释这两趟已完成的转向。本轮暂不修改这一独立问题，不混入调参接口实现。

规则：R `RUN-01`、`FIELD-06`、`PWR-01`；E `MOT-02`、`RUN-06`。速度单位为工程配置，不改正式规则；Q `FIELD-05/OBS-03/QR-04` 仍待技术答疑确认。
