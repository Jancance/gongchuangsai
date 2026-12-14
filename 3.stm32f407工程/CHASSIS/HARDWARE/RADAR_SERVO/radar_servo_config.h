#ifndef RADAR_SERVO_CONFIG_H
#define RADAR_SERVO_CONFIG_H
#ifndef RADAR_SERVO_COMPETITION_PWM
#if defined(APP_ZONE2_RADAR_NAV_ENABLE) && APP_ZONE2_RADAR_NAV_ENABLE
#define RADAR_SERVO_COMPETITION_PWM 1U
#else
#define RADAR_SERVO_COMPETITION_PWM 0U
#endif
#endif
/* PB6/TIM4_CH1 and PB7/TIM4_CH2 are both 180-degree servos in competition. */
#define RADAR_SERVO_COUNT 2U
/* 用户确认的镜像安装：上电初始位置与出发目标分别配置。 */
#if RADAR_SERVO_COMPETITION_PWM
#define RADAR_SERVO1_INIT_DEG 180.0f
#define RADAR_SERVO2_INIT_DEG 77.0f
#define RADAR_SERVO1_DEPLOY_DEG 0.0f
#define RADAR_SERVO2_DEPLOY_DEG 169.0f
#define RADAR_SERVO1_MAX_DEG 180.0f
#else
#define RADAR_SERVO1_INIT_DEG 0.0f
#define RADAR_SERVO2_INIT_DEG 180.0f
#define RADAR_SERVO1_DEPLOY_DEG 270.0f
#define RADAR_SERVO2_DEPLOY_DEG 45.0f
/* 用户明确要求手动180度命令；仅执行上层显式请求，不自动扫动。 */
#define RADAR_SERVO1_MAX_DEG 270.0f
#endif
#define RADAR_SERVO_TEST_MAX_DEG 180.0f
#define RADAR_SERVO2_MAX_DEG 180.0f
#define RADAR_SERVO_PERIOD_US 20000U
#define RADAR_SERVO_ZERO_US 500U
#define RADAR_SERVO_MAX_US 2500U
#define RADAR_ZONE_DEBOUNCE_MS 50U
/* PA1外部10k上拉：接地档为启停区1，悬空上拉档为启停区2。 */
#define RADAR_ZONE_LOW_ID 1U
#if RADAR_SERVO_ZERO_US < 400U || RADAR_SERVO_MAX_US > 2600U || RADAR_SERVO_ZERO_US >= RADAR_SERVO_MAX_US
#error Invalid_radar_servo_pulse_range
#endif
#endif
