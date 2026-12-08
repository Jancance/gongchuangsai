#ifndef VEHICLE_PARAMETERS_H
#define VEHICLE_PARAMETERS_H
#include <stdint.h>
#define VEHICLE_FIELD_MODE_NO_RADAR 0U
#define VEHICLE_FIELD_MODE_VM_CALIBRATION 1U
#define VEHICLE_FIELD_MODE_STRAIGHT_DEBUG 2U
#define VEHICLE_FIELD_MODE VEHICLE_FIELD_MODE_NO_RADAR
#define VEHICLE_SPEED_TRIAL160_MODE 0U
#define VEHICLE_SPEED_TRIAL160_DIRECTION 0U
#define VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY 0U
#define VEHICLE_SPEED_TRIAL_LATERAL_PEAK120 1U
#define VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL 1U
#define VEHICLE_SPEED_TRIAL160_LEFT_EARLY_DAMPING 0U
#define VEHICLE_SPEED_TRIAL160_LEFT_YAW_FEEDFORWARD 0U
#define VEHICLE_SOURCE_LIFT_RPM VEHICLE_LIFT_RPM
#define VEHICLE_LIFT_ACCEL_RPM_S 45055U /* All business lift moves; native homing independent. */
/* v1.12.2: source extension only; Stage3 profiles stay unchanged. */
#define VEHICLE_TRAVEL_EXTENSION_RPM 100.0f
#define VEHICLE_TRAVEL_EXTENSION_ACCEL_RPM_S 200U
#define VEHICLE_ROUGH_MIDDLE_RETRACT_RPM 200.0f
#define VEHICLE_SOURCE_EXTENSION_RPM 220.0f
#define VEHICLE_SOURCE_EXTENSION_ACCEL_RPM_S VEHICLE_EXTENSION_ACCEL_RPM_S
#define VEHICLE_EXTENSION_ACCEL_RPM_S 600U /* All ordinary extension moves; lift acceleration independent. */
#define SOURCE_OBSERVE_GRIP_DEG 210.0f /* Source observation at 65 mm. */
#define SOURCE_PREGRIP_DEG 145.0f /* Preclose during committed approach, without extra dwell. */
#define SOURCE_PREGRIP_PROGRESS_FRACTION 0.10f /* Measured stroke from actual start, either direction. */
/* 区 2 雷达两点校准测试。PC13 触发 ID 2 校准，成功后扫图一次，底盘原地待机。 */
//#define APP_ZONE2_RADAR_CALIBRATION_TEST 1U
/* 区 1 舵机单测。PC13 每按一次，在 500 µs 收拢和 2500 µs 端点命令之间切换。 */
//#define APP_ZONE1_RADAR_SERVO_TEST 1U
/* 区 1 步进测向。PC13 依次展开舵机、方向 0 走 32 半步、方向 1 回 32 半步、收拢舵机。展开后至少等 1 秒再试走。 */
//#define APP_ZONE1_RADAR_LIFT_TEST 1U
/* 区 1 正式发车放行。确认升降方向和 4000 半步行程后启用，PA1 低档可选区 1 跑八段，高档选区 2。 */
#define APP_ZONE1_RADAR_LIFT_CONFIRMED 1U
#define RADAR_ZONE1_DOWN_DIRECTION 0U
/* ================= 现场只改这一个文件，保存→Rebuild→Download =================
 * 调参单位：底盘距离cm、平移cm/s；机械臂Z为旧3200脉冲/圈的虚拟脉冲，
 * 伸缩mm仅沿用32脉冲/mm粗标；DM/舵机为角度deg、DM速度deg/s。
 * 本文件是工程E调试输入，坐标、路径、夹持和负载须现场逐段验证。
 */
#ifndef VEHICLE_INTEGRATED_ENABLE
#define VEHICLE_INTEGRATED_ENABLE 1U
#endif
#ifndef VEHICLE_TEST_STAGE
#define VEHICLE_TEST_STAGE 1U       /* 1~8：本次只调哪一大步骤。 */
#endif
#ifndef VEHICLE_RUN_ALL
#define VEHICLE_RUN_ALL 0U          /* 0单段；1从第1段连续执行八段。 */
#endif
#ifndef VEHICLE_REHEARSAL
#define VEHICLE_REHEARSAL 0U        /* 八段现场分别通过后才设1，整场180秒。 */
#endif
#ifndef VEHICLE_SCAN_BYPASS
#define VEHICLE_SCAN_BYPASS 1U      /* 当前按用户要求跳过扫码；不伪造任务码/计数。 */
#endif
#define VEHICLE_STAGE_TIMEOUT_MS 120000U
#define VEHICLE_REHEARSAL_MS 180000U

/* ---------- 上电停放：按键前DM/伸缩不自动运动 ---------- */
#ifndef STARTUP_GRIPPER_ANGLE_DEG
#define STARTUP_GRIPPER_ANGLE_DEG 130.0f
#endif
#ifndef STARTUP_CARRIER_ANGLE_DEG
#define STARTUP_CARRIER_ANGLE_DEG (-1.0f) /* 未定=-1不输出；填0~270后生效。 */
#endif
#define STARTUP_DM_SPEED_SCALE 1.0f /* Reference300deg/s; no startup half-speed override. */
/* 伸缩：回零开启时，按键后先按既有30RPM参数回零，确认本次完成才建参考。
 * 首次TEST_ONLY=1只测试回零，结束撤VM且不运行DM/底盘；无自动写回零参数。
 * HOME_ENABLE=0才使用手工ZERO/VALID流程；手推/失电/故障会使参考失效。
 */
/* 用户已确认缩回挡块及30RPM回零可用；先单次回零，再执行启动准备。
 * 改速度需另核驱动菜单并验证；不自动写参数，不把普通106RPM当回零速度。 */
#ifndef STARTUP_EXTENSION_HOME_ENABLE
#define STARTUP_EXTENSION_HOME_ENABLE 1U
#endif
/* 首次仅测伸缩回零，不启动DM或底盘；实物确认后改0再联调。 */
#ifndef STARTUP_EXTENSION_HOME_TEST_ONLY
#define STARTUP_EXTENSION_HOME_TEST_ONLY 1U
#endif
#define STARTUP_EXTENSION_HOME_RPM 30U
#define STARTUP_EXTENSION_HOME_TIMEOUT_MS 11000U
#define STARTUP_EXTENSION_REFERENCE_VALID 0U
#define STARTUP_EXTENSION_ZERO_DEG 0.0f
#define STARTUP_EXTENSION_EXTEND_SIGN (1)
#define STARTUP_EXTENSION_TARGET_MM 0.0f  /* 这里改按键后的固定伸出量，当前0~50粗标。 */
#define VEHICLE_EXTENSION_RPM 200.0f /* V5: back to v1.13 station dynamics (was 220 since v1.14.3). */
#define STARTUP_EXTENSION_RPM VEHICLE_TRAVEL_EXTENSION_RPM /* 按键启动时的伸缩速度，可在上限内调低。 */
/* 进站观察准备距离：到程序导航终点的剩余距离，单位mm。
 * 原料/粗加工/暂存共用；<=300mm触发一次。
 * 伸缩与4310真实到位后接入新鲜视觉，不等待底盘零速；抓取仍须停车。 */
#define VEHICLE_STATION_PREPARE_DISTANCE_MM 400.0f
#define VEHICLE_SOURCE_PREPARE_DISTANCE_MM 600.0f /* Source stations only, user 2026-11-27. */

#define VEHICLE_EXTENSION_PULSES_PER_MM 315.5f /* 2026-11-08 measured on hardware: 3306.4deg = 93mm -> 35.55 deg/mm; 35.55*3200/360=315.5. Short-stroke points (12/15mm) read 33 deg/mm but carry ~8% ruler error; the 93mm point wins. */
#define VEHICLE_BETWEEN_LEGS_MS 0U /* 已有停车核验，去掉重复的诊断停顿。 */
#define VEHICLE_X_ACCEL_RPM_S 45055U
/* 轮径/轮距/轴距为既有工程输入，非本次重新标定；常规现场先改逐段距离。 */
#define VEHICLE_WHEEL_DIAMETER_MM 77.0f
#define VEHICLE_TRACK_WIDTH_MM 212.0f
#define VEHICLE_WHEELBASE_MM 206.0f
/* 升降机械顶部对应驱动角；未确认时禁止Z动作，不影响只调底盘路线。 */
#define VEHICLE_LIFT_REFERENCE_VALID 0U
#define VEHICLE_LIFT_TOP_DEG 0.0f
#define VEHICLE_LIFT_DOWN_SIGN 1
#define VEHICLE_LIFT_MAX_TARGET_PULSES 26250.0f
/* v1.11 三个工位普通动作速度入口；不是电机实测转速，发包沿用现有乘10。
 * 伸缩：VEHICLE_EXTENSION_RPM；升降：VEHICLE_LIFT_RPM。
 * v1.13: extension wire acceleration=600RPM/s; fast-lift stays45055; homing unchanged.
 * 改这里后重建Integrated/Offline，不用Watch写业务参数。 */
#define VEHICLE_PARALLEL_X_ACCEL_RPM_S 6000U /* Legacy group/lift metadata; node6 always uses VEHICLE_EXTENSION_ACCEL_RPM_S. */
/* v1.11.1：仅原料区进站65mm观察准备恢复v1.10.2，不影响抓取循环速度。 */
#define VEHICLE_SOURCE_OBSERVE_EXTENSION_RPM 100.0f
#define VEHICLE_SOURCE_OBSERVE_EXTENSION_ACCEL 100U
#define VEHICLE_SOURCE_PICK_EXTENSION_RPM 250.0f
#define VEHICLE_LIFT_ASCENT_RPM 6000.0f
#define VEHICLE_LIFT_RPM 3000.0f /* v1.11.3候选；transport ceiling follows rpm*10. */
#define VEHICLE_DM_SPEED_DEG_S 300.0f /* 既有应用上限；逐行速度独立配置。 */
#define VEHICLE_DM_ZERO_RAW_DEG (-0.010928F) /* 既有逻辑左零基准，非本轮机械零点证明。 */
#define VEHICLE_GRIP_OPEN_DEG 165.0f
#define VEHICLE_GRIP_CLOSE_DEG 120.0f /* 上电95与旧动作表闭合5分开。 */
#define VEHICLE_CARRIER_REFERENCE_VALID 0U /* 调好三槽角后再填1，不拿历史0度当当前对齐。 */
#define VEHICLE_CARRIER_SLOT1_DEG 0.0f
#define VEHICLE_CARRIER_SLOT2_DEG 120.0f
#define VEHICLE_CARRIER_SLOT3_DEG 240.0f
#define VEHICLE_CARRIER_ARM_DEG 35.1079407f
#define VEHICLE_SOURCE_ARM_DEG 180.0f
#define VEHICLE_SOURCE_Z_PULSES 26250.0f
#define VEHICLE_CARRIER_Z_PULSES 7000.0f
#define VEHICLE_SAFE_Z_PULSES 0.0f
/* 后续工位实测后在这里填；-1拒绝执行，不能套用原料区高度。 */
#define VEHICLE_COARSE_Z_PULSES (-1.0f)
#define VEHICLE_STORAGE_Z_PULSES (-1.0f)
#define VEHICLE_STACK_Z_PULSES (-1.0f)
/* 工程运行范围与故障限值保留，普通调参不能用删除判断来绕过。 */
#define VEHICLE_MIN_ROUTE_CM 1.0f
#define VEHICLE_MAX_ROUTE_CM 210.0f
#define VEHICLE_MAX_TRANSLATION_CM_S 20.0f
/* ===== V5 (2026-12-06) switchable changes, from the V4.5.9.4 field evidence ====
 * 每一项都可以单独回退，不需要改控制代码。
 * 注意：C 预处理器不支持浮点常量，所以这里不做 #if 数值校验。 */
#ifndef VEHICLE_V5_ROUTE_SPEED_MM_S
#define VEHICLE_V5_ROUTE_SPEED_MM_S 2000.0f      /* was hard-coded 2000.0f (=full scale 2 m/s) */
#endif
#ifndef VEHICLE_V5_ROUTE_ACCEL_MM_S2
#define VEHICLE_V5_ROUTE_ACCEL_MM_S2 2500.0f     /* was 2500.0f, too sharp at 220 mm/s */
#endif
#ifndef VEHICLE_V5_HEADING_KI
#define VEHICLE_V5_HEADING_KI 0.10f             /* RPM/(deg*s); 0 = original pure PD */
#endif
#ifndef VEHICLE_V5_HEADING_INTEGRAL_LIMIT
#define VEHICLE_V5_HEADING_INTEGRAL_LIMIT 3.0f  /* deg*s anti-windup clamp */
#endif
#ifndef VEHICLE_V5_VISION_YAW_CLAMP_DEG
#define VEHICLE_V5_VISION_YAW_CLAMP_DEG 5.0f    /* camera yaw beyond this is ignored */
#endif
#ifndef VEHICLE_V5_STATION_CORRECTION_GRADED
#define VEHICLE_V5_STATION_CORRECTION_GRADED 1U /* 1 = source uses the coarse correction profile */
#endif
#ifndef VEHICLE_V5_EXTENSION_TRAVEL_PROFILE
#define VEHICLE_V5_EXTENSION_TRAVEL_PROFILE 0U /* 0 = v1.13: one extension profile, no travel derate */
#endif
#ifndef VEHICLE_V5_EXTENSION_RELATIVE_ONLY
#define VEHICLE_V5_EXTENSION_RELATIVE_ONLY 1U  /* 1 = v1.13: every extension frame is relative */
#endif
#ifndef VEHICLE_V5_SOURCE_CORRECTION_SPEED_SCALE
#define VEHICLE_V5_SOURCE_CORRECTION_SPEED_SCALE 0.6667f /* 2/3 of the correction speed, every station */
#endif
#ifndef VEHICLE_V5_SOURCE_X_BIAS_MM
#define VEHICLE_V5_SOURCE_X_BIAS_MM 5.0f        /* source correction settles 5 mm further +X, same pass */
#endif
#ifndef VEHICLE_V5_SOURCE_PICK_SHALLOWER_MM
#define VEHICLE_V5_SOURCE_PICK_SHALLOWER_MM 3.0f /* source shelf pickup descends 3 mm less */
#endif
#ifndef VEHICLE_V5_CARRIER_PICK_DEEPER_MM
#define VEHICLE_V5_CARRIER_PICK_DEEPER_MM 3.0f  /* carrier pickup (from the vehicle) 3 mm deeper */
#endif
#ifndef VEHICLE_V5_COARSE_PLACE_SHALLOWER_MM
#define VEHICLE_V5_COARSE_PLACE_SHALLOWER_MM 5.0f /* coarse ring placement 5 mm less deep */
#endif
#ifndef VEHICLE_V5_STAGE3_PREGRIP_DELTA_DEG
#define VEHICLE_V5_STAGE3_PREGRIP_DELTA_DEG (-3.0f) /* carrier pre-grip angle, negative = more open */
#endif
#ifndef VEHICLE_V5_SOURCE_PICK_EXTRA_LEFT_MM
#define VEHICLE_V5_SOURCE_PICK_EXTRA_LEFT_MM 10.0f   /* source left shelf pick, 10 mm deeper than now */
#endif
#ifndef VEHICLE_V5_SOURCE_PICK_EXTRA_RIGHT_MM
#define VEHICLE_V5_SOURCE_PICK_EXTRA_RIGHT_MM 10.0f  /* Another 5 mm deeper than V5.9. */
#endif
#ifndef VEHICLE_V5_SOURCE_PICK_EXTRA_LOWER_MM
#define VEHICLE_V5_SOURCE_PICK_EXTRA_LOWER_MM 10.0f  /* source lower shelf pick, 10 mm deeper than now */
#endif
#ifndef VEHICLE_V5_SOURCE_ACCEPT_SCALE
#define VEHICLE_V5_SOURCE_ACCEPT_SCALE 2.0f          /* source correction admission window, x of the coarse one */
#endif
#ifndef VEHICLE_V5_FIRST_TURN_MDEG
#define VEHICLE_V5_FIRST_TURN_MDEG 5000U             /* first piece turn requirement, 5 deg */
#endif
#ifndef VEHICLE_V5_FIRST_NEEDS_BEEP
#define VEHICLE_V5_FIRST_NEEDS_BEEP 0U               /* 0 = first pickup may go before the correction beep */
#endif
#ifndef VEHICLE_V5_SOURCE_CAMERA_YAW
#define VEHICLE_V5_SOURCE_CAMERA_YAW 0U              /* 0: OC3 rotation_mdeg is the turntable, not a body edge */
#endif
#ifndef VEHICLE_V5_DEPARTURE_HEADING_RESTORE
#define VEHICLE_V5_DEPARTURE_HEADING_RESTORE 0U /* 1 = restore the old HWT departure restore */
#endif
#ifndef VEHICLE_V5_SOURCE_REPEAT_ENABLE
#define VEHICLE_V5_SOURCE_REPEAT_ENABLE 1U      /* 1 = record/compare source visit 1 */
#endif
#ifndef VEHICLE_V5_SOURCE_REPEAT_POS_MM
#define VEHICLE_V5_SOURCE_REPEAT_POS_MM 8.0f    /* landing repeatability between visits */
#endif
#ifndef VEHICLE_V5_SOURCE_REPEAT_YAW_DEG
#define VEHICLE_V5_SOURCE_REPEAT_YAW_DEG 2.0f   /* departure heading repeatability */
#endif
#ifndef VEHICLE_V5_PRECAPTURE_ENABLE
#define VEHICLE_V5_PRECAPTURE_ENABLE 1U         /* 1 = A 档：机构一进入观察位姿就放行视觉 */
#endif
#ifndef VEHICLE_V5_SOURCE_REPEAT_HARD_GATE
#define VEHICLE_V5_SOURCE_REPEAT_HARD_GATE 1U   /* 1 = 不达标不放行底盘；0 = 只报告 */
#endif
#ifndef VEHICLE_V5_SOURCE_REPEAT_MAX_TRIES
#define VEHICLE_V5_SOURCE_REPEAT_MAX_TRIES 6U   /* 纠正尝试上限，超过则报 STATION 故障 */
#endif
/* ===== end V5 ===== */
#define VEHICLE_AXIS_TIMEOUT_MS 0U /* 0保留动作总等待无限；通信/服务间隔及整段截止仍保留。 */
#ifndef VEHICLE_MATERIAL_OBSERVATION_REQUIRED
#define VEHICLE_MATERIAL_OBSERVATION_REQUIRED 1U
#endif
/* 真实成功观察接口尚待视觉/执行反馈接入；0仅用于无物料路线调试，
 * 不能把0写成已完成夹持/载台库存/正确计数。正式自主不允许旁路。 */

typedef struct {uint32_t direction;float distance_cm,speed_cm_s;} VehicleDriveRow;
/* 方向：0前进、1左移、2右移、3后退；相对本段起始车头，当前不转底盘朝向。 */
#define VF(cm,speed) {0U,cm,speed}
#define VL(cm,speed) {1U,cm,speed}
#define VR(cm,speed) {2U,cm,speed}
#define VB(cm,speed) {3U,cm,speed}
#define VSTOP {0U,0.0f,0.0f}
#ifdef VEHICLE_PARAMETER_TABLES
static const VehicleDriveRow vehicle_drive[8][8]={
 /* 1 启停区1→扫码区：已经观察方向正确，距离/停车仍要量。 */
 {VF(15.0f,5.0f),VL(105.0f,10.0f),VSTOP},
 /* 2 扫码区→原料区：以下2~8是场地图推导候选，未实车验收。 */
 {VF(90.0f,10.0f),VR(96.0f,10.0f),VSTOP},
 /* 3 原料区→粗加工区 */
 {VL(192.0f,10.0f),VSTOP},
 /* 4 粗加工区→暂存区 */
 {VR(96.0f,10.0f),VF(96.0f,10.0f),VSTOP},
 /* 5 暂存区→原料区 */
 {VB(96.0f,10.0f),VR(96.0f,10.0f),VSTOP},
 /* 6 原料区→粗加工区 */
 {VL(192.0f,10.0f),VSTOP},
 /* 7 粗加工区→暂存区 */
 {VR(96.0f,10.0f),VF(96.0f,10.0f),VSTOP},
 /* 8 暂存区→本轮启停区（用户已确认）。区2仅镜像1/8段的最后接入横移。 */
 {VB(96.0f,10.0f),VB(90.0f,10.0f),VR(105.0f,10.0f),VB(15.0f,5.0f),VSTOP}
};
#endif

/* ---------- 各段机械臂动作：每一行都可改目标、速度和停留 ----------
 * opcode：0结束，1升降目标(虚拟脉冲)，2DM角度，3伸缩目标mm，
 * 4夹爪角度，5载盘角度，6停留ms，7原料→载台实物观察，
 * 8载台→工位放稳观察，9工位→载台观察。观察缺失时不记成功、不运输。
 * 舵机无独立速度命令，speed列填0；settle_ms只表示等待，不冒充反馈。
 * 下面使用三件循环：item=0/1/2自动选对应槽位；同批实例仍需任务反馈。
 */
typedef struct {uint32_t op;float target,speed;uint32_t settle_ms;} VehicleArmRow;
#define VA_END {0U,0.0f,0.0f,0U}
#define VA_Z(p,rpm) {1U,p,rpm,0U}
#define VA_DM(d,dps) {2U,d,dps,0U}
#define VA_EXT(mm,rpm) {3U,mm,rpm,0U}
#define VA_GRIP(d,wait_ms) {4U,d,0.0f,wait_ms}
#define VA_SLOT(wait_ms) {5U,-2.0f,0.0f,wait_ms} /* -2=本件槽位，其他数值为直接角。 */
#define VA_WAIT(ms) {6U,0.0f,0.0f,ms}
#define VA_OBSERVE(kind) {kind,0.0f,0.0f,0U}
#ifdef VEHICLE_PARAMETER_TABLES
static const uint32_t vehicle_arm_enable[8]={0U,1U,1U,1U,1U,1U,1U,0U};
#endif
#ifdef VEHICLE_PARAMETER_TABLES
static const uint32_t vehicle_arm_repeat[8]={1U,3U,3U,3U,3U,3U,3U,1U};
#endif
#ifdef VEHICLE_PARAMETER_TABLES
static const VehicleArmRow vehicle_arm_rows[8][32]={
 /* 第1段只调底盘；4310/伸缩并行准备由公共启动流程完成。 */
 {VA_END},
 /* 第2段：原料取一件→放对应车载槽→空爪安全高度→回运输角0。 */
 {VA_SLOT(1500U),VA_GRIP(VEHICLE_GRIP_OPEN_DEG,500U),VA_DM(VEHICLE_SOURCE_ARM_DEG,300.0f),
  VA_EXT(STARTUP_EXTENSION_TARGET_MM,106.0f),VA_Z(VEHICLE_SOURCE_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(VEHICLE_GRIP_CLOSE_DEG,500U),
  VA_Z(VEHICLE_SAFE_Z_PULSES,VEHICLE_LIFT_RPM),VA_DM(VEHICLE_CARRIER_ARM_DEG,300.0f),VA_Z(VEHICLE_CARRIER_Z_PULSES,VEHICLE_LIFT_RPM),
  VA_GRIP(VEHICLE_GRIP_OPEN_DEG,500U),VA_Z(VEHICLE_SAFE_Z_PULSES,VEHICLE_LIFT_RPM),VA_EXT(STARTUP_EXTENSION_TARGET_MM,106.0f),VA_DM(0.0f,300.0f),VA_OBSERVE(7U),VA_END},
 /* 第3段：载台→粗加工放稳→再取回载台；不接触地面后推移。 */
 {VA_SLOT(1500U),VA_DM(VEHICLE_CARRIER_ARM_DEG,300.0f),VA_Z(VEHICLE_CARRIER_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(VEHICLE_GRIP_CLOSE_DEG,500U),
  VA_Z(0.0f,VEHICLE_LIFT_RPM),VA_EXT(-2.0f,106.0f),VA_DM(180.0f,300.0f),VA_Z(VEHICLE_COARSE_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(VEHICLE_GRIP_OPEN_DEG,500U),VA_Z(0.0f,VEHICLE_LIFT_RPM),
  VA_OBSERVE(8U),VA_WAIT(500U),VA_Z(VEHICLE_COARSE_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(VEHICLE_GRIP_CLOSE_DEG,500U),VA_Z(0.0f,VEHICLE_LIFT_RPM),
  VA_DM(VEHICLE_CARRIER_ARM_DEG,300.0f),VA_Z(VEHICLE_CARRIER_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(VEHICLE_GRIP_OPEN_DEG,500U),
  VA_Z(0.0f,VEHICLE_LIFT_RPM),VA_EXT(STARTUP_EXTENSION_TARGET_MM,106.0f),VA_DM(0.0f,300.0f),VA_OBSERVE(9U),VA_END},
 /* 第4段：第一批暂存，不把第四段粗加工位置当同色码垛位置。 */
 {VA_SLOT(1500U),VA_DM(VEHICLE_CARRIER_ARM_DEG,300.0f),VA_Z(VEHICLE_CARRIER_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(VEHICLE_GRIP_CLOSE_DEG,500U),
  VA_Z(0.0f,VEHICLE_LIFT_RPM),VA_EXT(-2.0f,106.0f),VA_DM(180.0f,300.0f),VA_Z(VEHICLE_STORAGE_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(VEHICLE_GRIP_OPEN_DEG,500U),VA_Z(0.0f,VEHICLE_LIFT_RPM),
  VA_EXT(STARTUP_EXTENSION_TARGET_MM,106.0f),VA_DM(0.0f,300.0f),VA_OBSERVE(8U),VA_END},
 /* 第5段：第二批取料。可单独改本段每个动作，不影响第2段。 */
 {VA_SLOT(1500U),VA_GRIP(165.0f,500U),VA_DM(180.0f,300.0f),VA_EXT(STARTUP_EXTENSION_TARGET_MM,106.0f),
  VA_Z(VEHICLE_SOURCE_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(120.0f,500U),VA_Z(0.0f,VEHICLE_LIFT_RPM),VA_DM(VEHICLE_CARRIER_ARM_DEG,300.0f),
  VA_Z(VEHICLE_CARRIER_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(165.0f,500U),VA_Z(0.0f,VEHICLE_LIFT_RPM),VA_EXT(STARTUP_EXTENSION_TARGET_MM,106.0f),VA_DM(0.0f,300.0f),VA_OBSERVE(7U),VA_END},
 /* 第6段：第二批粗加工，可独立改高度和停留。 */
 {VA_SLOT(1500U),VA_DM(VEHICLE_CARRIER_ARM_DEG,300.0f),VA_Z(VEHICLE_CARRIER_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(120.0f,500U),VA_Z(0.0f,VEHICLE_LIFT_RPM),
  VA_EXT(-2.0f,106.0f),VA_DM(180.0f,300.0f),VA_Z(VEHICLE_COARSE_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(165.0f,500U),VA_Z(0.0f,VEHICLE_LIFT_RPM),VA_OBSERVE(8U),
  VA_WAIT(500U),VA_Z(VEHICLE_COARSE_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(120.0f,500U),VA_Z(0.0f,VEHICLE_LIFT_RPM),VA_DM(VEHICLE_CARRIER_ARM_DEG,300.0f),
  VA_Z(VEHICLE_CARRIER_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(165.0f,500U),VA_Z(0.0f,VEHICLE_LIFT_RPM),VA_EXT(STARTUP_EXTENSION_TARGET_MM,106.0f),VA_DM(0.0f,300.0f),VA_OBSERVE(9U),VA_END},
 /* 第7段：码垛高度独立；真实同色底层和落稳确认接入后才可全自动。 */
 {VA_SLOT(1500U),VA_DM(VEHICLE_CARRIER_ARM_DEG,300.0f),VA_Z(VEHICLE_CARRIER_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(120.0f,500U),VA_Z(0.0f,VEHICLE_LIFT_RPM),
  VA_EXT(-2.0f,106.0f),VA_DM(180.0f,300.0f),VA_Z(VEHICLE_STACK_Z_PULSES,VEHICLE_LIFT_RPM),VA_GRIP(165.0f,500U),VA_Z(0.0f,VEHICLE_LIFT_RPM),VA_EXT(STARTUP_EXTENSION_TARGET_MM,106.0f),VA_DM(0.0f,300.0f),VA_OBSERVE(8U),VA_END},
 {VA_END}
};
#endif
/* 对应每个工位/每件的伸缩目标；未示教=-1，先填实测再做带物料动作。
 * 原料区目前沿用启动固定伸出量；粗加工/暂存/码垛可分别配置。 */
#ifdef VEHICLE_PARAMETER_TABLES
static const float vehicle_station_extension_mm[8][3]={
 {0,0,0},{STARTUP_EXTENSION_TARGET_MM,STARTUP_EXTENSION_TARGET_MM,STARTUP_EXTENSION_TARGET_MM},
 {-1,-1,-1},{-1,-1,-1},{STARTUP_EXTENSION_TARGET_MM,STARTUP_EXTENSION_TARGET_MM,STARTUP_EXTENSION_TARGET_MM},
 {-1,-1,-1},{-1,-1,-1},{0,0,0}};
#endif

#define SOURCE_MCU_CYCLE_ENABLE 1U /* 保留取料模块的扫码兼容服务。 */
#define VEHICLE_STAGE3_STANDALONE_ENABLE 0U
#define VEHICLE_STAGE3_PROFILE_PRESET_ENABLE 1U
/* Explicit manual full-route trial: storage placements stay unverified. */
#ifndef APP_ZONE2_UNVERIFIED_TRIAL_ENABLE
#define APP_ZONE2_UNVERIFIED_TRIAL_ENABLE 1U
#endif
#define VEHICLE_STAGE3_STANDALONE_COLORS {2U,1U,5U}
#define VEHICLE_STAGE3_STANDALONE_SLOTS {2U,1U,5U}
#define VEHICLE_STAGE3_STANDALONE_RINGS {2U,1U,3U}
#define VEHICLE_STAGE3_STANDALONE_CARRIER_DEG 36.5f /* 取槽姿态，度。 */
#define VEHICLE_STAGE3_STANDALONE_OBSERVE_DEG 180.55f /* 观测姿态，度。 */
#define VEHICLE_STAGE3_PICK_EXTRA_PULSES 1200.0f /* User2026-12-01: +3mm in the 400 virtual-pulses/mm domain. */
#define VEHICLE_STAGE3_STANDALONE_PICK_PULSES (8003.47f+VEHICLE_STAGE3_PICK_EXTRA_PULSES+2.0f*SOURCE_LIFT_PULSES_PER_MM+VEHICLE_V5_CARRIER_PICK_DEEPER_MM*SOURCE_LIFT_PULSES_PER_MM) /* Carrier pickup only: 3 mm shallower than V4.5.7, V5 deepens it again. */
#define VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG {224.48699951171875f,180.55f,139.5509033203125f}
#define VEHICLE_STAGE3_STANDALONE_RING_X_MM {43.0f,0.0f,70.5f}
#define VEHICLE_STAGE3_STANDALONE_PLACE_PULSES {61802.22274305556f,60795.02378472222f,63002.22274305556f}
#define VEHICLE_STAGE3_STANDALONE_RECOVER_PULSES {61802.22274305556f+VEHICLE_STAGE3_PICK_EXTRA_PULSES,61595.02378472222f+VEHICLE_STAGE3_PICK_EXTRA_PULSES+3.0f*SOURCE_LIFT_PULSES_PER_MM,63002.22274305556f+VEHICLE_STAGE3_PICK_EXTRA_PULSES} /* rough recovery pickup, 3mm deeper */
#define VEHICLE_EXTENSION_CALIBRATION_ONLY 0U
#define SOURCE_CYCLE_TEST_215 0U
#define VEHICLE_LIFT_RULER_ONLY 0U /* 2026-11-07 integration: full-vehicle profile; wheels CAN / Vision_Poll / Stage2Body all enabled, LiftRuler controller remains the node5 actuator. Isolated node5-only bring-up is finished (integration11). */
#define VEHICLE_DM_LEFTUP_SHORT_RETURN 1U /* User: left-up short path, 180deg clockwise. */
#define SOURCE_INITIAL_DM_START_MIN_DEG (-5.0f) /* 用户2026-11-18确认：仅首次180度/65mm并行起点下限，后续仍为-2度。 */
#define VEHICLE_EXTENSION_HOME_ONLY 0U
#define VEHICLE_DM_STARTUP_ONLY 0U
#define VEHICLE_STARTUP_GROUP_ONLY 0U
#define VEHICLE_STARTUP_GROUP_BEFORE_ROUTE 1U
#define VEHICLE_STARTUP_GROUP_ENABLE (VEHICLE_STARTUP_GROUP_ONLY || VEHICLE_STARTUP_GROUP_BEFORE_ROUTE)
#define STARTUP_GROUP_GRIPPER_ANGLE_DEG 135.0f
#define STARTUP_GROUP_CARRIER_ANGLE_DEG 0.0f
#define STARTUP_GROUP_SERVO_SETTLE_MS 1500U /* PWM后等待，不冒充实物到位反馈。 */
#define VEHICLE_EXTENSION_HOLD_CONFIRM_SAMPLES 3U
#define VEHICLE_EXTENSION_HOLD_TIMEOUT_MS 2000U
#define VEHICLE_EXTENSION_HOLD_POSITION_TOL_DEG 3.0f /* 2.0deg=0.55mm低于回零重复性 */
#define VEHICLE_EXTENSION_HOME_DIRECTION 1U
#define VEHICLE_EXTENSION_HOME_RPM 30U
#define VEHICLE_EXTENSION_HOME_DRIVER_TIMEOUT_MS 10000U
#define VEHICLE_EXTENSION_HOME_DETECT_RPM 300U
#define VEHICLE_EXTENSION_HOME_DETECT_CURRENT_MA 800U
#define VEHICLE_EXTENSION_HOME_DETECT_TIME_MS 60U
#define SOURCE_LIFT_PULSES_PER_MM 400.0f /* 原1600/4，虚拟脉冲/mm */
/* User 2026-11-21: lift moving path corridor only; final arrival/EXT stay unchanged. */
#define SOURCE_LIFT_MOVING_CORRIDOR_MM 2.0f
#define SOURCE_LIFT_MOVING_CORRIDOR_DEG (SOURCE_LIFT_MOVING_CORRIDOR_MM * SOURCE_LIFT_PULSES_PER_MM * 360.0f / 3200.0f)
#define SOURCE_GRIP_LEAD_MM 30.0f
#define VEHICLE_PICKUP_CLAMP_TO_LIFT_MS 100U /* 夹紧指令后等待100ms，再允许回缩/回升。 */
#define VEHICLE_RING_PLACE_RELEASE_MS 100U
#define VEHICLE_RING_RECOVERY_YAW_RISE_MM 120.0f
#define VEHICLE_ROUGH_RECOVERY_YAW_RISE_MM 70.0f /* Loaded return of all three rough-stage pieces. */
#define VEHICLE_STAGE3_POST_PLACE_YAW_RISE_MM 70.0f /* Post-release yaw gate for rough and storage placement. */
#define VEHICLE_ROUGH_FIRST_RECOVERY_EXTENSION_RPM 100.0f /* First pickup approach only. */
#define VEHICLE_ROUGH_FIRST_RECOVERY_EXTENSION_ACCEL_RPM_S 200U
#define SOURCE_LOWER_PICK_YAW_RISE_MM 30.0f /* Lower source pickup only. */
#define SOURCE_PICK_PULSES 29700U /* 原118800/4，物理下降74.25mm不变 */
#define SOURCE_PICK_EXTRA_DESCENT_MM 3.0f /* User2026-12-01: down/left/right source pickup all descend 3mm deeper. */
/* Carrier yaw acceptance for source release and storage pickup, degrees. */
#define VEHICLE_CARRIER_YAW_DONE_DEG 2.0f
#define SOURCE_RETURN_PULSES 600U /* v1.11：提前合并3mm回升，回盘到观察高度直接松爪。 */
#define SOURCE_HOME_BACKOFF_PULSES 600U /* 原2400/4，回零退出1.5mm */
/* 用户2026-11-25：首次回零后的退让到位容差，单位为电机角度，不是毫米。
 * 零速、位置新鲜度、连续三次到位及编码器复核条件保留。 */
#define SOURCE_HOME_BACKOFF_DONE_DEG 0.5f
#define SOURCE_HOME_EXIT_TOLERANCE_PULSES 400U /* 1 mm at 400 virtual pulses/mm. */
#define SOURCE_TOP_TOLERANCE_DEG 45.0f /* v1.13: 1.0mm at400virtual pulses/mm; departure uses same arrival tolerance. */
#define SOURCE_EXTENSION_DONE_DEG (5.0f * VEHICLE_EXTENSION_PULSES_PER_MM * 360.0f / 3200.0f) /* User2026-11-15: normal arrival5mm; zero unchanged. */
/* 用户批准B：站位保持局部容错；普通行驶与全局CAN健康时效不变。 */
#define VEHICLE_STATION_HOLD_ZERO_RPM 1.0f /* 真实RPM，绝不把非零反馈伪写成零。 */
#define VEHICLE_STATION_HOLD_ZERO_REPLIES 3U
#define VEHICLE_STATION_HOLD_STALL_REPLIES 5U /* 仅0x04；失能及0x08仍立即失败。 */
#define VEHICLE_STATION_HOLD_IO_ATTEMPTS 3U /* 每阶段累计失败上限，成功完成该阶段才重置。 */
#define VEHICLE_STATION_HOLD_RECOVERIES 1U /* 内部重建一次；最终99仍交原停止路径。 */
#define VEHICLE_STATION_HOLD_INTERVAL_MS 20U
#define VEHICLE_STATION_HOLD_PLATFORM_GRACE_MS 300U /* 无真实故障的准入恢复等待。 */
#define VEHICLE_STATION_HOLD_IO_BUDGET_MS 20U /* 保持命令整笔事务预算；单帧读取沿用6ms。 */
#define SOURCE_FIRST_RECOVERY_CORRIDOR_MM 20.0f
#define SOURCE_EXTENSION_CORRIDOR_DEG (12.0f * VEHICLE_EXTENSION_PULSES_PER_MM * 360.0f / 3200.0f) /* User2026-11-30:12mm path window;arrival unchanged. */
#define SOURCE_OVERLAP_HOVER_PULSES 15600U /* 原39mm/80mm净空点，按新400p/mm换算 */
#define SOURCE_LOADED_PARTIAL_RETRACT_MM 60.0f /* MATLAB轨迹段，非新增停车门限 */
/* Separate budgets for third-piece yaw preparation and navigation ACK. */
#define SOURCE_DEPARTURE_YAW_PREP_MS 800U
/* Only the final in-place turn on both source-to-rough navigation legs. */
#define VEHICLE_ROUGH_ARRIVAL_YAW_BRAKE_TIME_S 0.50f
#define VEHICLE_ROUGH_ARRIVAL_YAW_RATE_LEAD_S 0.16f
#define SOURCE_DEPARTURE_WHEEL_ACK_MS 800U
#define SOURCE_DEPARTURE_COMMIT_MS 1600U /* Total phase 8 budget before station commit. */
#define SOURCE_FIRST_PICK_STABLE_MS 500U /* First source target only; Pi must match this value. */
#define SOURCE_RELEASE_DWELL_MS 200U /* 松爪脉冲生效后计时，用户指定 */
#define SOURCE_OBSERVE_PULSES 600U /* 回到原框选的顶部1.5mm退出位 */
#define STAGE3_CARRY_PLACE_EXT_ORIGIN_DEG (3.0f * VEHICLE_EXTENSION_PULSES_PER_MM * 360.0f / 3200.0f)
#define SOURCE_EXTENSION_ZERO_DONE_DEG (2.0f * VEHICLE_EXTENSION_PULSES_PER_MM * 360.0f / 3200.0f) /* User2026-12-01: at-home/zero window widened 0.5mm -> 2mm (17.75deg -> 70.99deg). */
#define SOURCE_WHEEL_HOLD_SPEED_RAW 37U /* 已有15mm/s低速档折算；Emm输入速度/10 */
#endif
