#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#include "../../USER/vehicle_parameters.h"
#include "vehicle_tuning.h"
#ifndef APP_ZONE2_NAV_ENABLE
#define APP_ZONE2_NAV_ENABLE 0U
#endif
#if APP_ZONE2_NAV_ENABLE > 1U
#error Zone2_nav_enable_invalid
#endif
#ifndef APP_ZONE2_NAV_MOTION_ENABLE
#define APP_ZONE2_NAV_MOTION_ENABLE 0U
#endif
#if APP_ZONE2_NAV_MOTION_ENABLE > 1U || (APP_ZONE2_NAV_MOTION_ENABLE && !APP_ZONE2_NAV_ENABLE)
#error Zone2_nav_motion_requires_navigation
#endif
#ifndef APP_ZONE2_POSE_TRACE_ENABLE
#define APP_ZONE2_POSE_TRACE_ENABLE 0U
#endif
#if APP_ZONE2_POSE_TRACE_ENABLE > 1U || (APP_ZONE2_POSE_TRACE_ENABLE && !APP_ZONE2_NAV_MOTION_ENABLE)
#error Zone2_pose_trace_requires_navigation_motion
#endif
#ifndef APP_CONTINUOUS_MAP_ENABLE
#define APP_CONTINUOUS_MAP_ENABLE 0U
#endif
#if APP_CONTINUOUS_MAP_ENABLE > 1U
#error Continuous_map_enable_invalid
#endif
#ifndef APP_MAP_NAV_RESIDUAL_ENABLE
#define APP_MAP_NAV_RESIDUAL_ENABLE 0U
#endif
#if APP_MAP_NAV_RESIDUAL_ENABLE > 1U || (APP_MAP_NAV_RESIDUAL_ENABLE && !APP_CONTINUOUS_MAP_ENABLE)
#error Map_nav_residual_requires_continuous_map
#endif
#ifndef APP_BASELINE40_ENABLE
#define APP_BASELINE40_ENABLE 0U
#endif
#if APP_BASELINE40_ENABLE > 1U
#error Baseline40_enable_invalid
#endif
#define APP_BASELINE40_ACTIVE (APP_BASELINE40_ENABLE && APP_IS_DEBUG && (APP_TEST_MODE == 3U))
#ifndef APP_ZONE2_RADAR_CALIBRATION_TEST
#define APP_ZONE2_RADAR_CALIBRATION_TEST 0U
#endif
#if APP_ZONE2_RADAR_CALIBRATION_TEST > 1U || (APP_ZONE2_RADAR_CALIBRATION_TEST && !APP_ZONE2_NAV_ENABLE)
#error Zone2_radar_calibration_test_requires_navigation
#endif
#ifndef APP_ZONE2_MISSION_ENABLE
#define APP_ZONE2_MISSION_ENABLE 0U
#endif
#if APP_ZONE2_MISSION_ENABLE > 1U || (APP_ZONE2_MISSION_ENABLE && (!APP_ZONE2_NAV_MOTION_ENABLE || APP_ZONE2_RADAR_CALIBRATION_TEST))
#error Zone2_mission_requires_active_navigation
#endif
#ifndef APP_ZONE2_UNVERIFIED_TRIAL_ENABLE
#define APP_ZONE2_UNVERIFIED_TRIAL_ENABLE 0U
#endif
#if APP_ZONE2_UNVERIFIED_TRIAL_ENABLE > 1U || \
    (APP_ZONE2_UNVERIFIED_TRIAL_ENABLE && (!APP_ZONE2_NAV_ENABLE || !APP_ZONE2_NAV_MOTION_ENABLE || !APP_ZONE2_MISSION_ENABLE))
#error Zone2_unverified_trial_requires_full_mission_navigation
#endif
#include "zdt_emm_config.h"
#include "app_entry_config.h"
#ifndef ICM45686_RAW_ENABLE
#if VEHICLE_SPEED_TRIAL160_MODE == 2U
#define ICM45686_RAW_ENABLE 1U
#else
#define ICM45686_RAW_ENABLE 0U
#endif
#endif
#ifndef APP_SPEED_TRIAL160
#define APP_SPEED_TRIAL160 (VEHICLE_SPEED_TRIAL160_MODE != 0U)
#endif
#ifndef APP_SPEED_TRIAL160_DIRECTION
#define APP_SPEED_TRIAL160_DIRECTION VEHICLE_SPEED_TRIAL160_DIRECTION
#endif
#ifndef APP_FORWARD_RESPONSE_TRIAL
#define APP_FORWARD_RESPONSE_TRIAL 0U
#endif
#if APP_FORWARD_RESPONSE_TRIAL > 2U
#error Invalid_forward_response_trial
#endif
#if APP_FORWARD_RESPONSE_TRIAL && (VEHICLE_FIELD_MODE != VEHICLE_FIELD_MODE_STRAIGHT_DEBUG || \
    VEHICLE_SPEED_TRIAL160_MODE != 2U || APP_SPEED_TRIAL160_DIRECTION != 0U || \
    VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY || VEHICLE_INTEGRATED_ENABLE || VEHICLE_STAGE1_ENABLE)
#error Forward_response_trial_requires_forward_Field2_motion_profile
#endif
#ifndef APP_SPEED_TRIAL160_DISTANCE_EXTENSION
#define APP_SPEED_TRIAL160_DISTANCE_EXTENSION 0U
#endif
#if APP_SPEED_TRIAL160 != (VEHICLE_SPEED_TRIAL160_MODE != 0U) || \
    APP_SPEED_TRIAL160_DIRECTION != VEHICLE_SPEED_TRIAL160_DIRECTION
#error Speed_trial160_mode_requires_matching_vehicle_parameters
#endif
/* 0 forward, 1 reverse, 2 left, 3 right. */
#define APP_SPEED_TRIAL160_BASE_RPM 397U
#define APP_SPEED_TRIAL160_HEADING_MAX_RPM 20U
#define APP_SPEED_TRIAL160_HEADING_KP_RPM_PER_DEG 2.5f /* Reverse baseline. */
#define APP_SPEED_TRIAL160_HEADING_KD_RPM_PER_DPS 0.20f
#define APP_SPEED_TRIAL160_FORWARD_HEADING_KP_RPM_PER_DEG 2.75f /* Forward field-tested. */
#define APP_SPEED_TRIAL160_FORWARD_HEADING_KD_RPM_PER_DPS 0.25f
#define APP_SPEED_TRIAL160_LEFT_HEADING_KP_RPM_PER_DEG 1.50f /* Left field-tested. */
#define APP_SPEED_TRIAL160_LEFT_HEADING_KD_RPM_PER_DPS 0.30f
#define APP_SPEED_TRIAL160_RIGHT_HEADING_KP_RPM_PER_DEG 2.5f /* Right field-tested. */
#define APP_SPEED_TRIAL160_RIGHT_HEADING_KD_RPM_PER_DPS 0.30f
#define APP_SPEED_TRIAL160_MAX_RPM (APP_SPEED_TRIAL160_BASE_RPM + APP_SPEED_TRIAL160_HEADING_MAX_RPM)
#if APP_SPEED_TRIAL160 > 1U || APP_SPEED_TRIAL160_DIRECTION > 3U
#error Invalid_speed_trial160_configuration
#endif
#if APP_SPEED_TRIAL160_DISTANCE_EXTENSION > 1U || (APP_SPEED_TRIAL160_DISTANCE_EXTENSION && !APP_SPEED_TRIAL160)
#error Invalid_speed_trial160_distance_extension
#endif
#if APP_SPEED_TRIAL160_DISTANCE_EXTENSION && APP_SPEED_TRIAL160_DIRECTION >= 2U && !VEHICLE_SPEED_TRIAL_LATERAL_PEAK120
#error Lateral_distance_extension_requires_measured_peak120_profile
#endif
#if VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY && !APP_SPEED_TRIAL160
#error Speed_trial160_VM_setup_requires_speed_trial
#endif
#if APP_SPEED_TRIAL160 && (!APP_IS_DEBUG || !APP_ZONE2_NAV_MOTION_ENABLE || \
    !APP_ZONE2_MISSION_ENABLE || APP_ZONE2_RADAR_CALIBRATION_TEST || \
    APP_MOTOR_OFFLINE_ONLY || !ZDT_EMM_SETTINGS_CONFIRMED)
#error Speed_trial160_requires_exclusive_debug_profile
#endif
#if VEHICLE_SPEED_TRIAL160_MODE == 2U && ICM45686_RAW_ENABLE != 1U
#error Speed_trial160_motion_requires_raw_ICM
#endif
#ifndef APP_ZONE1_RADAR_SERVO_TEST
#define APP_ZONE1_RADAR_SERVO_TEST 0U
#endif
#ifndef APP_ZONE1_RADAR_LIFT_CONFIRMED
#define APP_ZONE1_RADAR_LIFT_CONFIRMED 0U
#endif
#if APP_ZONE1_RADAR_LIFT_CONFIRMED > 1U || RADAR_ZONE1_DOWN_DIRECTION > 1U
#error Invalid_Zone1_radar_lift_reference
#endif
#ifndef APP_ZONE1_RADAR_LIFT_TEST
#define APP_ZONE1_RADAR_LIFT_TEST 0U
#endif
#if APP_ZONE1_RADAR_SERVO_TEST > 1U || APP_ZONE1_RADAR_LIFT_TEST > 1U || \
    (APP_ZONE1_RADAR_SERVO_TEST && APP_ZONE1_RADAR_LIFT_TEST) || \
    ((APP_ZONE1_RADAR_SERVO_TEST || APP_ZONE1_RADAR_LIFT_TEST) && \
    (!APP_IS_DEBUG || !APP_ZONE2_NAV_ENABLE || APP_ZONE2_RADAR_CALIBRATION_TEST || APP_BASELINE40_ENABLE))
#error Zone1_radar_servo_test_requires_exclusive_debug_entry
#endif
#if APP_SPEED_TRIAL160 && (APP_ZONE1_RADAR_SERVO_TEST || APP_ZONE1_RADAR_LIFT_TEST)
#error Speed_trial160_cannot_run_with_zone1_radar_tests
#endif
#ifndef APP_STRAIGHT_CAPTURE_ENABLE
#define APP_STRAIGHT_CAPTURE_ENABLE 0U
#endif
#if APP_STRAIGHT_CAPTURE_ENABLE > 1U || (APP_STRAIGHT_CAPTURE_ENABLE && !APP_BASELINE40_ACTIVE)
#error Straight_capture_requires_Baseline40
#endif
#if VEHICLE_INTEGRATED_ENABLE && APP_IS_COMPETITION
#error Integrated_field_debug_is_not_verified_competition_profile
#endif
#if APP_BASELINE40_ENABLE && (!APP_IS_DEBUG || APP_TEST_MODE != 3U || VEHICLE_INTEGRATED_ENABLE)
#error Baseline40_requires_debug3_and_no_integrated_entry
#endif
#if APP_BASELINE40_ENABLE && (!defined(VEHICLE_STAGE1_ENABLE) || VEHICLE_STAGE1_ENABLE)
#error Baseline40_requires_explicit_stage1_disabled
#endif
#ifndef APP_VM_CALIBRATION_ONLY_ENABLE
#define APP_VM_CALIBRATION_ONLY_ENABLE 0U
#endif
#if APP_VM_CALIBRATION_ONLY_ENABLE > 1U
#error Vm_calibration_only_enable_invalid
#endif
#if APP_VM_CALIBRATION_ONLY_ENABLE && !APP_IS_DEBUG
#error Vm_calibration_only_requires_debug_entry
#endif
#ifndef APP_VM_ONLY_ENABLE
#define APP_VM_ONLY_ENABLE 0U
#endif
#if APP_VM_ONLY_ENABLE > 1U
#error Vm_only_enable_invalid
#endif
#if APP_VM_ONLY_ENABLE && !APP_BASELINE40_ACTIVE
#error Vm_only_requires_dedicated_baseline40_debug
#endif
#define APP_BASELINE40_RPM 100U
#define APP_BASELINE40_LEFT_RPM 102U
#ifndef APP_LEFT40_DRIFT_TRIM_ENABLE
#define APP_LEFT40_DRIFT_TRIM_ENABLE 0U
#endif
#if APP_LEFT40_DRIFT_TRIM_ENABLE > 1U
#error Left40_drift_trim_enable_invalid
#endif
#define APP_LEFT40_DRIFT_RATIO 0.02f
#ifndef APP_RIGHT40_FORWARD_TRIM_ENABLE
#define APP_RIGHT40_FORWARD_TRIM_ENABLE 0U
#endif
#if APP_RIGHT40_FORWARD_TRIM_ENABLE > 1U
#error Right40_forward_trim_enable_invalid
#endif
#if APP_RIGHT40_FORWARD_TRIM_ENABLE && !APP_BASELINE40_ACTIVE
#error Right40_forward_trim_requires_baseline40_debug
#endif
#define APP_RIGHT40_FORWARD_RATIO 0.01f
#ifndef APP_LEFT_NAV_RESIDUAL_ENABLE
#define APP_LEFT_NAV_RESIDUAL_ENABLE 0U
#endif
#if APP_LEFT_NAV_RESIDUAL_ENABLE > 1U
#error Left_nav_residual_enable_invalid
#endif
#if APP_LEFT_NAV_RESIDUAL_ENABLE && !APP_BASELINE40_ACTIVE
#error Left_nav_residual_requires_baseline40_debug
#endif
#define APP_LEFT_NAV_RESIDUAL_COEFFICIENT 0.0179055385f
#define APP_LEFT_NAV_RESIDUAL_WEIGHT 0.5f
#ifndef APP_DIRECTION_NAV_RESIDUAL_ENABLE
#define APP_DIRECTION_NAV_RESIDUAL_ENABLE 0U
#endif
#if APP_DIRECTION_NAV_RESIDUAL_ENABLE > 1U
#error Direction_nav_residual_enable_invalid
#endif
#if APP_DIRECTION_NAV_RESIDUAL_ENABLE && !APP_BASELINE40_ACTIVE
#error Direction_nav_residual_requires_baseline40_debug
#endif
#define APP_NAV_RESIDUAL_ACTIVE (APP_LEFT_NAV_RESIDUAL_ENABLE || APP_DIRECTION_NAV_RESIDUAL_ENABLE)
#define APP_RIGHT_NAV_RESIDUAL_COEFFICIENT -0.0110117302776f
#define APP_FORWARD_NAV_RESIDUAL_COEFFICIENT -0.00753449552346f
#define APP_BACKWARD_NAV_RESIDUAL_COEFFICIENT 0.00614032994653f
#ifndef APP_MAIN_NAV_RESIDUAL_ENABLE
#define APP_MAIN_NAV_RESIDUAL_ENABLE 0U
#endif
#if APP_MAIN_NAV_RESIDUAL_ENABLE > 1U
#error Main_nav_residual_enable_invalid
#endif
#if APP_MAIN_NAV_RESIDUAL_ENABLE && !APP_NAV_RESIDUAL_ACTIVE
#error Main_nav_residual_requires_direction_scope
#endif
#define APP_LEFT_MAIN_NAV_COEFFICIENT -0.00670232061578f
#define APP_RIGHT_MAIN_NAV_COEFFICIENT -0.00634297364924f
#define APP_FORWARD_MAIN_NAV_COEFFICIENT -0.00281456044014f
#define APP_BACKWARD_MAIN_NAV_COEFFICIENT -0.00457267364223f
#ifndef APP_CONTROL_DISTANCE_RATIO_ENABLE
#define APP_CONTROL_DISTANCE_RATIO_ENABLE 0U
#endif
#if APP_CONTROL_DISTANCE_RATIO_ENABLE > 1U
#error Control_distance_ratio_enable_invalid
#endif
#if APP_CONTROL_DISTANCE_RATIO_ENABLE && !APP_BASELINE40_ACTIVE
#error Control_distance_ratio_requires_baseline40_debug
#endif
#define APP_FORWARD_CONTROL_DISTANCE_RATIO 0.99604743083f
#define APP_LEFT_CONTROL_DISTANCE_RATIO 1.00047641734f
#define APP_RIGHT_CONTROL_DISTANCE_RATIO 1.00015875536f
#define APP_BACKWARD_CONTROL_DISTANCE_RATIO 0.998573466476f
#define APP_BASELINE40_MM 2100.0f
#define APP_BASELINE40_MM_S 400.0f
#define APP_BASELINE40_ACCEL_MM_S2 150.0f
#define APP_BASELINE40_JERK_MM_S3 300.0f
#define APP_BASELINE40_FEEDBACK_RPM 130U
#define APP_BASELINE40_RUN_MS 12779U
#define APP_PERIMETER_TRIAL_ACTIVE (APP_TURN_TUNE_ACTIVE ? 0U : 1U)
#define APP_PERIMETER_GROUP_MS 300000U
#include "route_config.h"
#define APP_TURN_TUNE_ACTIVE (VEHICLE_TURN_TUNE_ENABLE && (VEHICLE_FIELD_MODE == VEHICLE_FIELD_MODE_TURN_DEBUG) && APP_IS_DEBUG && (APP_TEST_MODE == 3U) && !VEHICLE_INTEGRATED_ENABLE && !VEHICLE_STAGE1_ENABLE)
#if APP_TURN_TUNE_ACTIVE && (!APP_ZONE2_NAV_ENABLE || !APP_ZONE2_NAV_MOTION_ENABLE || !APP_ZONE2_MISSION_ENABLE || APP_ZONE2_UNVERIFIED_TRIAL_ENABLE)
#error Turn_tune_requires_shared_compile_dependencies_with_zone_runtime_disabled
#endif
#if VEHICLE_TURN_TUNE_ENABLE > 1U || (VEHICLE_TURN_TUNE_ENABLE && VEHICLE_FIELD_MODE != VEHICLE_FIELD_MODE_TURN_DEBUG)
#error Turn_tune_requires_isolated_turn_debug_field_mode
#endif
#ifndef APP_TURN90_90_ENABLE
#define APP_TURN90_90_ENABLE 0U
#endif
#if APP_TURN90_90_ENABLE > 1U
#error Turn90_90_enable_invalid
#endif
#define APP_TURN90_90_ACTIVE ((APP_TURN90_90_ENABLE && APP_BASELINE40_ACTIVE) || APP_TURN_TUNE_ACTIVE)
#if APP_TURN90_90_ENABLE && !APP_BASELINE40_ACTIVE && !APP_TURN_TUNE_ACTIVE
#error Turn90_90_requires_baseline40_debug
#endif
/* Explicit single-turn debug candidate. Ordinary rotation remains capped at5RPM. */
#ifndef APP_TURN_BRAKE_TRIAL_ENABLE
#define APP_TURN_BRAKE_TRIAL_ENABLE 1U
#endif
#if APP_TURN_BRAKE_TRIAL_ENABLE > 1U
#error Turn_brake_trial_enable_invalid
#endif
#define APP_TURN_BRAKE_TRIAL_ACTIVE (APP_TURN_BRAKE_TRIAL_ENABLE && APP_ROUTE_USE_CUSTOM && APP_IS_DEBUG && (APP_TEST_MODE == 3U))
#ifndef APP_TURN_BRAKE_TRIAL_DPS
#define APP_TURN_BRAKE_TRIAL_DPS 30U
#endif
#if APP_TURN_BRAKE_TRIAL_DPS != 15U && APP_TURN_BRAKE_TRIAL_DPS != 30U && !(APP_TURN90_90_ACTIVE && APP_TURN_BRAKE_TRIAL_DPS == 90U)
#error Turn_brake_trial_speed_invalid
#endif
#define APP_TURN_BRAKE_MAX_RPM ((APP_TURN_BRAKE_TRIAL_DPS == 90U) ? 82U : ((APP_TURN_BRAKE_TRIAL_DPS == 30U) ? 27U : 13U))
#define APP_TURN_BRAKE_FEEDBACK_RPM ((APP_TURN_BRAKE_TRIAL_DPS == 90U) ? 130U : ((APP_TURN_BRAKE_TRIAL_DPS == 30U) ? 40U : 30U))
#if APP_TURN90_90_ENABLE && APP_TURN_BRAKE_TRIAL_DPS != 90U
#error Turn90_90_requires_explicit_90dps
#endif

/* 低速距离S曲线候选，默认关闭；仅调试mode3，仍不超过15RPM。
 * 下列数值为软件候选，未做载物/刹车实测，不作为提速许可。 */
#ifndef APP_DISTANCE_SCURVE_ENABLE
#define APP_DISTANCE_SCURVE_ENABLE 0U
#endif
#if APP_DISTANCE_SCURVE_ENABLE > 1U
#error Distance_scurve_enable_invalid
#endif
#define APP_DISTANCE_SCURVE_ACTIVE ((APP_DISTANCE_SCURVE_ENABLE || (APP_ROUTE_USE_CUSTOM && APP_ROUTE_SPEED_TRIAL_ENABLE)) && APP_IS_DEBUG && (APP_TEST_MODE == 3U))
#if (APP_ROUTE_SPEED_TRIAL_ENABLE != 0U) && (APP_ROUTE_SPEED_TRIAL_ENABLE != 1U)
#error Route_speed_trial_enable_invalid
#endif
#define APP_ROUTE_SPEED_TRIAL_ACTIVE (APP_ROUTE_SPEED_TRIAL_ENABLE && APP_ROUTE_USE_CUSTOM && APP_DISTANCE_SCURVE_ACTIVE)
/* 左移地面标定候选：默认关闭，仅新路线调试构建启用。 */
#ifndef APP_LEFT_TRIM_ENABLE
#define APP_LEFT_TRIM_ENABLE 0U
#endif
#if APP_LEFT_TRIM_ENABLE > 1U
#error Left_trim_enable_invalid
#endif
#define APP_LEFT_TRIM_ACTIVE (APP_LEFT_TRIM_ENABLE && APP_ROUTE_SPEED_TRIAL_ACTIVE)
#define APP_LEFT_DISTANCE_SCALE 0.98092315f /* See ODOM_CALIBRATION_20261127.md. */
#define APP_LEFT_BACKWARD_RATIO 0.01670644f
#define APP_DISTANCE_SCURVE_ACCEL_MM_S2 40.0f
#define APP_DISTANCE_SCURVE_JERK_MM_S3 80.0f
#define APP_DISTANCE_SCURVE_TRACK_MM 50.0f
#define APP_DISTANCE_SCURVE_ARRIVAL_MM 2.0f
#define APP_DISTANCE_SCURVE_FINAL_WAIT_MS 2000U
/* 位置跟随候选：P目标经过二阶临界阻尼平滑，单位RPM。
 * 低速预留1RPM及A/jerk余量；20cm/s专用余量见motion_trial20.h。
 * 末端接近为整数1RPM，不能据此宣称实际轮速jerk连续。 */
#define APP_DISTANCE_SCURVE_FOLLOW_KP 0.5f
#define APP_DISTANCE_SCURVE_FOLLOW_RPM 1.0f
#define APP_DISTANCE_SCURVE_FOLLOW_OMEGA 1.0f
#define APP_DISTANCE_SCURVE_APPROACH_RPM 1U
/* 20cm/s单条调试预设，默认关闭；不得用于定时/横移/比赛入口。 */
#ifndef APP_SPEED20_TRIAL_ENABLE
#define APP_SPEED20_TRIAL_ENABLE 0U
#endif
#if APP_SPEED20_TRIAL_ENABLE > 1U
#error Speed20_trial_enable_invalid
#endif
#define APP_SPEED20_TRIAL_ACTIVE (APP_SPEED20_TRIAL_ENABLE && APP_DISTANCE_SCURVE_ACTIVE)
#define APP_SPEED20_TRIAL_RPM 52U
#define APP_SPEED20_TRIAL_MM 2100.0f
#define APP_SPEED20_TRIAL_MM_S 200.0f
#define APP_SPEED20_FEEDBACK_RPM 80U
#define APP_SPEED20_RUN_MS 25000U

/* 初始化提示次数：0静音，1默认，可改为3 */
#define APP_INIT_BEEP_COUNT    2U

/* 单次鸣叫和两次之间的间隔，单位：毫秒 */
#define APP_BEEP_ON_MS         200U
#define APP_BEEP_GAP_MS        200U
/* 启动按键连续稳定时间，单位：毫秒 */
#define APP_START_KEY_DEBOUNCE_MS    20U

/* 开发专用PC13脱机测试；设0恢复原扫码启动，非正式比赛模式 */
#define APP_CHASSIS_KEY_TEST_ENABLE 0U
/* 1为静止校准验证、强制VM0；当前0改用下方受控转动测试。 */
#define APP_HWT_STATIC_TEST 0U
/* 无线Watch显式请求：只运行5RPM单段转动10秒，默认VM关闭。 */
#define APP_HWT_TURN_TEST 0U
/* 当前顺时针对照；0恢复已验证逆时针，1为顺时针。 */
#define APP_HWT_TURN_CLOCKWISE 1U
/* 串口双向专用测试：VM强制关闭，所有运动入口禁用；0恢复原运动配置。 */
/* 测试入口：0手动运动，1无线收发，2串口单次平移。改此处后重新编译下载。 */
/* 3为组合动作测试，默认关闭；不与串口发车同时启用。 */
/* APP_ENTRY / APP_DEBUG_MODE见app_entry_config.h，不再在此修改。 */
#if APP_TEST_MODE > 3U
#error App_test_mode_invalid
#endif
#define APP_UART_LINK_TEST (APP_IS_DEBUG && (APP_TEST_MODE == 1U))
/* 串口平移开发模式：CRC遥测、两步启动、1秒通信失效取消。 */
#define APP_SERIAL_MOTION_CONTROL (APP_IS_DEBUG && ((APP_TEST_MODE == 2U) || (APP_TEST_MODE == 3U)))
/* 位置诊断只读：0可关闭采样/PM1输出，不改变TM1和运动入口。 */
#define APP_POSITION_DIAGNOSTIC (APP_SERIAL_MOTION_CONTROL || APP_IS_COMPETITION)
#if (APP_POSITION_DIAGNOSTIC != 0U) && (APP_POSITION_DIAGNOSTIC != 1U)
#error Position_diagnostic_invalid
#endif
#define APP_HEADING_SESSION_TEST 1U
/* 前进航向保持开发模式；0切回已验证的原地转角会话。 */
#define APP_FORWARD_HOLD_TEST 1U
#if APP_SERIAL_MOTION_CONTROL && (APP_UART_LINK_TEST || !APP_HEADING_SESSION_TEST || !APP_FORWARD_HOLD_TEST)
#error Serial_motion_requires_exclusive_translation_runtime
#endif
/* 平移模式：0前进、1车体左移、2车体右移；仅编译选择，不在运动中切换。 */
#define APP_TRANSLATION_HOLD_MODE 2U
#define APP_LATERAL_HOLD_BASE_RPM 15U
#define APP_LATERAL_HOLD_MAX_RPM (APP_LATERAL_HOLD_BASE_RPM + 2U)
#define APP_LATERAL_HOLD_FEEDBACK_LIMIT_RPM 30U
#define APP_LATERAL_HOLD_RUN_MS 8000U
#if (APP_TRANSLATION_HOLD_MODE > 2U)
#error Translation_hold_mode_invalid
#endif
#if (APP_LATERAL_HOLD_BASE_RPM < 3U) || (APP_LATERAL_HOLD_BASE_RPM > 15U)
#error Lateral_hold_base_speed_out_of_trial_bounds
#endif
#if APP_LATERAL_HOLD_FEEDBACK_LIMIT_RPM < APP_LATERAL_HOLD_MAX_RPM
#error Lateral_hold_feedback_limit_below_command_limit
#endif
#if (APP_LATERAL_HOLD_RUN_MS == 0U) || (APP_LATERAL_HOLD_RUN_MS > 10000U)
#error Lateral_hold_run_duration_out_of_trial_bounds
#endif
#define APP_TRANSLATION_HOLD_RUN_MS ((APP_TRANSLATION_HOLD_MODE == 0U) ? APP_FORWARD_HOLD_RUN_MS : APP_LATERAL_HOLD_RUN_MS)
/* 本轮加速候选；纠偏仍限2RPM，最大命令随基础速度同步。 */
#define APP_FORWARD_HOLD_BASE_RPM 15U
#define APP_FORWARD_HOLD_MAX_RPM (APP_FORWARD_HOLD_BASE_RPM + 2U)
/* 前进测试反馈保护阈值，独立于目标和纠偏命令上限。 */
#define APP_FORWARD_HOLD_FEEDBACK_LIMIT_RPM 30U
#if APP_FORWARD_HOLD_FEEDBACK_LIMIT_RPM < APP_FORWARD_HOLD_MAX_RPM
#error Forward_hold_feedback_limit_below_command_limit
#endif
#if (APP_FORWARD_HOLD_BASE_RPM < 3U) || (APP_FORWARD_HOLD_BASE_RPM > 15U)
#error Forward_hold_base_speed_out_of_trial_bounds
#endif
#define APP_FORWARD_HOLD_RUN_MS 8000U
#if (APP_FORWARD_HOLD_RUN_MS == 0U) || (APP_FORWARD_HOLD_RUN_MS > 10000U)
#error Forward_hold_run_duration_out_of_trial_bounds
#endif
#if APP_FORWARD_HOLD_TEST && !APP_HEADING_SESSION_TEST
#error Forward_hold_requires_heading_runtime_backend
#endif
/* 航向调试上电准备试验值，不代表测得VM电压已稳定。 */
#define APP_HEADING_POWER_SETTLE_MS 1000U
/* 30度低速分段减速试验的有限会话截止，包含执行器准备。 */
#define APP_HEADING_RUN_MS ((APP_TEST_MODE == 3U) ? 30000U : 20000U)
/* 当前实车航向会话到位容差；旧软件自检默认配置保持原值。 */
#define APP_HEADING_TOLERANCE_DEG 1.0f
#if (APP_HEADING_RUN_MS <= 1000U) || (APP_HEADING_RUN_MS > 30000U)
#error Heading_run_deadline_out_of_test_bounds
#endif
#if (APP_HEADING_POWER_SETTLE_MS == 0U) || (APP_HEADING_POWER_SETTLE_MS >= 5000U)
#error Heading_power_settle_must_fit_existing_wait_deadline
#endif

#if APP_HWT_STATIC_TEST && APP_HWT_TURN_TEST
#error HWT_test_modes_must_be_exclusive
#endif
#define APP_HWT_BAUD 115200U
#define APP_CHASSIS_KEY_READY_MS 5000U

#if APP_HEADING_SESSION_TEST && (APP_HWT_STATIC_TEST || APP_HWT_TURN_TEST || APP_CHASSIS_KEY_TEST_ENABLE)
#error Heading_session_mode_must_be_exclusive
#endif

#if APP_CONTINUOUS_MAP_ENABLE && (!APP_POSITION_DIAGNOSTIC || !APP_HEADING_SESSION_TEST || APP_TEST_MODE != 3U)
#error Continuous_map_requires_existing_odometry_owner
#endif
#if APP_ZONE2_NAV_ENABLE && (!APP_CONTINUOUS_MAP_ENABLE || APP_TEST_MODE != 3U || APP_BASELINE40_ACTIVE || \
    (APP_VM_CALIBRATION_ONLY_ENABLE && VEHICLE_FIELD_MODE != VEHICLE_FIELD_MODE_VM_CALIBRATION))
#error Zone2_nav_requires_continuous_map_and_the_normal_mode3_tasks
#endif
#endif

/* Offline experiment. Not a vehicle-ready firmware or persistent motor configuration. */
#define APP_FINE_RPM_OFFLINE_ONLY 0U
#define APP_FINE_RPM_VEHICLE 1U
