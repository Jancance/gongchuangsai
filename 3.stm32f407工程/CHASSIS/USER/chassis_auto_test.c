#include "chassis_auto_test.h"
#include "startup_axes.h"
#include "chassis_direction_guard.h"
#include "zdt_emm_protocol.h"
#include "motion_distance_limits.h"
#include "chassis_kinematics.h"
#include "can.h"
#include "safety.h"
#include "freertos_hooks.h"
#include "task.h"
#include <stddef.h>
#include "power.h"
#if APP_ZONE2_NAV_ENABLE
#include "fusion_motion.h"
#include "watchdog.h"
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
#include "region_dispatch.h"
#endif
#endif
#if APP_BASELINE40_ACTIVE
#include "app_odometry.h"
#include "app_motion_runtime.h"
#include "app_entry.h"
#include "heading_source.h"
#include <float.h>
#endif
#if APP_DISTANCE_SCURVE_ACTIVE
#include <math.h>
#endif

/* 将新读到的3A供原CAN监督使用，不伪造采样时间 */
extern volatile uint32_t g_can_poll_result[4];
extern volatile uint32_t g_can_poll_flags[4];
extern volatile TickType_t g_can_poll_tick[4];
extern volatile uint32_t g_can_poll_count[4];

volatile uint32_t g_chassis_auto_request = 0U;
volatile uint32_t g_chassis_auto_dry_run = 1U;
volatile uint32_t g_chassis_auto_mode = 1U;
volatile uint32_t g_chassis_auto_state = CHASSIS_AUTO_IDLE;
volatile uint32_t g_chassis_auto_segment = 0U;
volatile uint32_t g_chassis_auto_active = 0U;
volatile uint32_t g_chassis_auto_cut_vm = 0U;
volatile uint32_t g_chassis_auto_session = 0U;
volatile uint32_t g_chassis_auto_result = 0U;
volatile uint32_t g_chassis_auto_cause = 0U;
volatile uint32_t g_chassis_auto_io_result = 0U;
volatile uint32_t g_chassis_auto_last_address = 0U;
volatile uint32_t g_chassis_auto_start_mask[3] = {0U};
volatile uint32_t g_chassis_auto_stop_mask[3] = {0U};
volatile float g_chassis_auto_driver_rpm[4] = {0};

#if APP_POSITION_DIAGNOSTIC
static ChassisPositionSnapshot s_position;
static ChassisOdometrySamples s_odometry_samples;
/* 仅在原锁内记录整数，不在串口中断屏蔽期间进行位置计算。 */
static void Auto_OdometrySample(uint32_t wheel,uint32_t result,uint32_t sign,uint32_t raw,uint32_t ms)
{
    if(result==1U) {
        s_odometry_samples.sign[wheel]=sign; s_odometry_samples.raw[wheel]=raw;
        s_odometry_samples.ms[wheel]=ms; s_odometry_samples.mask|=1UL<<wheel;
    } else s_odometry_samples.mask &= ~(1UL<<wheel);
}
static TickType_t s_position_tick[4];
static uint32_t s_position_valid, s_position_due;
static ChassisPositionEndpoints s_endpoints[CHASSIS_POSITION_ENDPOINT_CAPACITY];
static uint32_t s_endpoint_count, s_endpoint_index;
/* 有界历史仅供同一时刻的位置比较，不外推，不延长400ms时效。 */
#define AUTO_POSITION_HISTORY 16U
typedef struct { uint32_t ms; float mm; } AutoPositionPoint;
static AutoPositionPoint s_position_history[4][AUTO_POSITION_HISTORY];
static uint32_t s_position_history_count[4], s_position_history_head[4];
static uint32_t s_alignment_seen, s_alignment_ms;
static uint32_t s_left_trim_tick, s_left_trim_valid, s_left_trim_rpm;
static float s_left_trim_mm, s_position_trim_mm[4];
static void Auto_LeftTrimAdvance(uint32_t now_ms)
{
    if (s_left_trim_valid)
        s_left_trim_mm-=(float)(now_ms-s_left_trim_tick)*0.001f*(float)s_left_trim_rpm*
            (3.14159265358979323846f*77.0f/60.0f);
    s_left_trim_tick=now_ms; s_left_trim_valid=1U;
}
static void Auto_PositionRemember(uint32_t wheel, uint32_t ms, float mm)
{
    uint32_t n = s_position_history_head[wheel];
    s_position_history[wheel][n].ms = ms;
    s_position_history[wheel][n].mm = mm;
    s_position_history_head[wheel] = (n+1U)%AUTO_POSITION_HISTORY;
    if (s_position_history_count[wheel] < AUTO_POSITION_HISTORY)
        s_position_history_count[wheel]++;
}
static uint32_t Auto_PositionAt(uint32_t wheel, uint32_t ms, float *mm)
{
    uint32_t j, count = s_position_history_count[wheel];
    AutoPositionPoint upper = {0U,0.0f};
    uint32_t have_upper = 0U;
    for (j=0U; j<count; j++)
    {
        AutoPositionPoint point = s_position_history[wheel]
            [(s_position_history_head[wheel]+AUTO_POSITION_HISTORY-1U-j)%AUTO_POSITION_HISTORY];
        int32_t offset = (int32_t)(point.ms-ms);
        if (!offset) { *mm=point.mm; return 1U; }
        if (offset>0) { upper=point; have_upper=1U; }
        else
        {
            uint32_t span=upper.ms-point.ms;
            if (!have_upper || !span || span>=400U) return 0U;
            *mm=point.mm+(upper.mm-point.mm)*(float)(ms-point.ms)/(float)span;
            return 1U;
        }
    }
    return 0U;
}
static void Auto_PositionReset(uint32_t session)
{
    ChassisPositionSnapshot empty = {0};
    uint32_t i;
    s_position = empty; s_position.session = session;
    s_alignment_seen = s_alignment_ms = 0U;
    s_left_trim_tick=s_left_trim_valid=s_left_trim_rpm=0U;s_left_trim_mm=0.0f;
    for(i=0U;i<4U;i++) s_position_trim_mm[i]=0.0f;
    for (i=0U;i<4U;i++) s_position_history_count[i]=s_position_history_head[i]=0U;
    if (session == 0U) s_endpoint_count = 0U;
    s_endpoint_index = CHASSIS_POSITION_ENDPOINT_CAPACITY;
    if (session && s_endpoint_count < CHASSIS_POSITION_ENDPOINT_CAPACITY)
    {
        ChassisPositionEndpoints endpoint = {0};
        endpoint.session = session;
        endpoint.translation_mode = 4U; /* 3表示非平移/尚未指定。 */
        s_endpoint_index = s_endpoint_count++;
        s_endpoints[s_endpoint_index] = endpoint;
    }
    s_position_valid = s_position_due = 0U;
    for (i = 0U; i < 4U; i++) s_position_tick[i] = 0U;
}
#endif
static uint32_t s_vm_requested, s_used, s_mode;
static uint32_t s_motor_index, s_monitor_cursor, s_monitor_between;
static uint32_t s_status_valid, s_speed_valid, s_run_started, s_stop_due;
static uint32_t s_status[4];
static TickType_t s_status_tick[4], s_speed_tick[4];
static TickType_t s_total_tick, s_phase_tick, s_run_tick;
static ChassisMotorCommand s_commands[3][4];
static ChassisDirectionGuard s_direction_guard[4];
/* V11.1.13: grace for transient g_can_guard_ready drops at station/QR handoff.
 * Only the run-time monitor (Auto_CheckLocked) is relaxed; hard faults and
 * admission gates keep the strict check. 0 means no active grace window. */
#define CHASSIS_GUARD_GRACE_MS 500U
static TickType_t s_guard_grace_tick = 0U;
/* 正常停车后结束本次序列，记录首次请求时刻。 */
static uint32_t s_finish_requested = 0U;
/* 仅BeginHeading会话使用，旧三段测试不走动态更新。 */
static uint32_t s_heading_session = 0U;
static uint32_t s_turn_brake_trial;
static uint32_t s_forward_hold = 0U;
static uint32_t s_translation_mode = 0U;
static uint32_t s_translation_base_rpm, s_translation_run_ms;
static uint32_t s_route_trial;
static uint32_t s_distance_mode, s_distance_reached, s_distance_fault_reason;
static uint32_t s_translation_applied_base;
static float s_distance_target_mm, s_distance_progress_mm;
#if !APP_DISTANCE_SCURVE_ACTIVE
#define AUTO_DISTANCE_GOAL_MM s_distance_target_mm
#endif
#if APP_DISTANCE_SCURVE_ACTIVE
static MotionProfile s_distance_profile;
#define AUTO_DISTANCE_GOAL_MM (s_profile_active?s_distance_profile.distance_mm:s_distance_target_mm)
static MotionProfileSample s_distance_reference;
static uint32_t s_profile_active, s_profile_done;
static float s_profile_mm_per_rpm_s;
static float s_profile_follow_rpm, s_profile_follow_rate;
static TickType_t s_profile_follow_tick;

#endif
#if APP_POSITION_DIAGNOSTIC
static uint32_t s_distance_max_rpm;
static uint32_t s_distance_seen_ms[4], s_distance_seen_raw[4], s_distance_seen_sign[4];
#endif
static float s_heading_initial_rpm = 0;
static float s_heading_pending_rpm = 0, s_heading_applied_rpm = 0;
static TickType_t s_heading_update_tick = 0U;
/* 最近一次合法轮速提交时间，与实际四轮更新起点分开。 */
static TickType_t s_heading_command_tick = 0U;
static ChassisHeadingRequest s_heading_request = {0, 1U, 0U};
static TickType_t s_heading_request_tick = 0U;
static uint32_t s_heading_request_valid = 0U;
#if APP_TEST_MODE == 3U
static uint32_t s_sequence_hold, s_sequence_continue;
#define AUTO_SEQUENCE_HOLD() (s_sequence_hold)
#else
#define AUTO_SEQUENCE_HOLD() (0U)
#endif

#if APP_BASELINE40_ACTIVE
static uint32_t s_lateral_enabled, s_lateral_tick_valid;
static uint32_t s_lateral_tick_ms, s_lateral_begin_ms;
static float s_lateral_vy;
static int32_t s_lateral_applied_deci;
volatile ChassisAutoTailSnapshots g_chassis_auto_tail_snapshots;
static void Auto_TailSnapshotsResetLocked(void)
{
    volatile uint8_t *bytes=(volatile uint8_t *)&g_chassis_auto_tail_snapshots;
    uint32_t i;
    for(i=0U;i<sizeof(g_chassis_auto_tail_snapshots);i++) bytes[i]=0U;
    g_chassis_auto_tail_snapshots.format_version=1U;
    g_chassis_auto_tail_snapshots.session=g_chassis_auto_session;
}
static void Auto_TailSnapshotRecordLocked(uint32_t slot, TickType_t now)
{
    volatile ChassisAutoTailSnapshot *p=&g_chassis_auto_tail_snapshots.slot[slot];
    uint32_t ms=(uint32_t)now*portTICK_PERIOD_MS;
    if(!s_lateral_enabled || !s_profile_active || !g_chassis_auto_active ||
       g_chassis_auto_tail_snapshots.session!=g_chassis_auto_session ||
       (g_chassis_auto_tail_snapshots.valid_mask&4U) ||
       (slot==0U && (g_chassis_auto_tail_snapshots.valid_mask&1U))) return;
    p->now_ms=ms; p->run_tick_ms=(uint32_t)s_run_tick*portTICK_PERIOD_MS;
    p->common_ms=s_alignment_ms;
    p->follow_tick_ms=(uint32_t)s_profile_follow_tick*portTICK_PERIOD_MS;
    p->common_mean_mm=s_distance_progress_mm;
    p->reference_position_mm=s_distance_reference.position_mm;
    p->reference_rpm=s_distance_reference.speed_mm_s/s_profile_mm_per_rpm_s;
    p->follow_rpm=s_profile_follow_rpm; p->follow_rate_rpm_s=s_profile_follow_rate;
    p->pending_base_rpm=s_translation_base_rpm; p->applied_base_rpm=s_translation_applied_base;
    p->flags=(s_profile_active?CHASSIS_TAIL_PROFILE_ACTIVE:0U) |
        (s_profile_done?CHASSIS_TAIL_PROFILE_DONE:0U) |
        (s_run_started?CHASSIS_TAIL_RUN_STARTED:0U) |
        (s_distance_reached?CHASSIS_TAIL_REACHED_BEFORE_EVENT:0U) |
        (s_stop_due?CHASSIS_TAIL_STOP_DUE_BEFORE_EVENT:0U) |
        (s_finish_requested?CHASSIS_TAIL_FINISH_BEFORE_EVENT:0U) |
        (s_alignment_seen?CHASSIS_TAIL_ALIGNMENT_SEEN:0U) |
        (s_alignment_seen && ms-s_alignment_ms<400U?CHASSIS_TAIL_COMMON_FRESH:0U);
    g_chassis_auto_tail_snapshots.valid_mask|=1UL<<slot;
    if(slot==0U) g_chassis_auto_tail_snapshots.entry_count++;
    else if(slot==1U) g_chassis_auto_tail_snapshots.freeze_count++;
    else g_chassis_auto_tail_snapshots.arrival_count++;
}
void ChassisAuto_ReadTailSnapshots(ChassisAutoTailSnapshots *snapshot)
{
    if(!snapshot) return;
    taskENTER_CRITICAL();
    *snapshot=g_chassis_auto_tail_snapshots;
    taskEXIT_CRITICAL();
}
static void Auto_LateralReset(void)
{
    s_lateral_enabled=s_lateral_tick_valid=0U;
    s_lateral_tick_ms=s_lateral_begin_ms=0U;
    s_lateral_vy=0.0f; s_lateral_applied_deci=0;
}
static float Auto_LateralClamp(float value,float limit)
{ return value>limit ? limit : (value< -limit ? -limit : value); }
/* Trigonometry is outside the state lock; current age/session is checked again inside. */
static float Auto_LateralTarget(const AppOdometryBaseline40 *od,uint32_t begin_ms,uint32_t now_ms,uint32_t *valid)
{
    float angle,delta,e,value;
    *valid=0U;
    if(!od->anchor_valid || (int32_t)(od->reference_set_ms-begin_ms)<0 ||
       !od->pose.valid || od->pose.reasons || od->pose.continuity_lost || od->pose.local_origin ||
       now_ms-od->pose.sample_ms>=ODOM_WHEEL_MAX_AGE_MS ||
       !(od->origin_x_mm>=-FLT_MAX && od->origin_x_mm<=FLT_MAX) ||
       !(od->origin_y_mm>=-FLT_MAX && od->origin_y_mm<=FLT_MAX) ||
       !(od->heading_offset_deg>=-FLT_MAX && od->heading_offset_deg<=FLT_MAX) ||
       !(od->path_heading_deg>=-180.0f && od->path_heading_deg<=180.0f) ||
       !(od->pose.heading_deg>=-180.0f && od->pose.heading_deg<=180.0f) ||
       !(od->pose.x_mm>=-FLT_MAX && od->pose.x_mm<=FLT_MAX) ||
       !(od->pose.y_mm>=-FLT_MAX && od->pose.y_mm<=FLT_MAX)) return 0.0f;
    angle=od->path_heading_deg*0.01745329251994329577f;
    delta=od->pose.heading_deg-od->path_heading_deg;
    if(delta>180.0f) delta-=360.0f;
    if(delta< -180.0f) delta+=360.0f;
    e=-sinf(angle)*(od->pose.x_mm-od->origin_x_mm)+cosf(angle)*(od->pose.y_mm-od->origin_y_mm);
    value=-0.75f*e*cosf(delta*0.01745329251994329577f);
    if(!(value>=-FLT_MAX && value<=FLT_MAX)) return 0.0f;
    *valid=1U;
    return value;
}
static uint32_t Auto_LateralHeadingFresh(const AppHeadingSource *heading,uint32_t ready,uint32_t now_ms)
{
    return ready==1U && heading->healthy==1U && now_ms-heading->sample_ms<100U &&
        App_HeadingFrameAge(heading,now_ms,1U)<100U &&
        App_HeadingFrameAge(heading,now_ms,2U)<100U &&
        heading->yaw_deg>=-180.0f && heading->yaw_deg<=180.0f &&
        heading->rate_dps>=-2000.0f && heading->rate_dps<=2000.0f;
}
static float Auto_LateralFeedforwardPerRpm(const AppOdometryBaseline40 *od,
    const AppHeadingSource *heading,uint32_t ready,uint32_t now_ms)
{
    float delta,value;
    if(!Auto_LateralHeadingFresh(heading,ready,now_ms)) return 0.0f;
    delta=heading->yaw_deg+od->heading_offset_deg-od->path_heading_deg;
    if(!(delta>=-FLT_MAX && delta<=FLT_MAX)) return 0.0f;
    delta=fmodf(delta,360.0f);
    if(delta>180.0f) delta-=360.0f;
    if(delta< -180.0f) delta+=360.0f;
    if(delta< -10.0f || delta>10.0f) return 0.0f;
    value=-0.5f*3.14159265358979323846f*g_chassis_geometry.wheel_diameter_mm/60.0f*
        tanf(delta*0.01745329251994329577f);
    return (value>=-FLT_MAX && value<=FLT_MAX) ? value:0.0f;
}
static uint32_t Auto_LateralStepLocked(uint32_t now_ms,float target,float heading,
    int32_t *heading_deci,int32_t *lateral_deci)
{
    int32_t limit,q;
    float factor,budget,step;
    uint32_t elapsed=s_lateral_tick_valid ? now_ms-s_lateral_tick_ms : 0U;
    if(!Chassis_Baseline40Budget(s_translation_base_rpm,heading,heading_deci,&limit,&factor)) return 0U;
    s_lateral_tick_ms=now_ms; s_lateral_tick_valid=1U;
    if(elapsed>100U) elapsed=100U;
    budget=(float)limit*factor;
    s_lateral_vy=Auto_LateralClamp(s_lateral_vy,budget);
    target=Auto_LateralClamp(target,budget);
    step=20.0f*(float)elapsed*0.001f;
    s_lateral_vy+=Auto_LateralClamp(target-s_lateral_vy,step);
    s_lateral_vy=Auto_LateralClamp(s_lateral_vy,budget);
    q=(int32_t)(fabsf(s_lateral_vy)/factor);
    if(q>limit) q=limit;
    *lateral_deci=s_lateral_vy<0.0f ? -q:q;
    return 1U;
}
#endif

/* 以下带Locked的函数只在短临界区内操作内存，不等待CAN */
/* detail：1命令过期，2状态/速度过期，3端点批次过期，4端点读失败，
 * 5运行位置读失败，6状态/速度读失败，7缺起点，8距离保护；0其它原因。 */
/* 批次诊断只读写有界内存，不发串口、不等待CAN，不改变控制判断。 */
#if APP_IS_DEBUG
static ChassisBatchDiagnostic s_batch_history[CHASSIS_BATCH_DIAGNOSTIC_CAPACITY];
static ChassisBatchDiagnostic s_batch_current;
static ChassisBatchStatistics s_batch_statistics;
static uint32_t s_batch_count, s_batch_head, s_batch_id, s_batch_open;
static TickType_t s_batch_generated_tick;
static uint32_t s_batch_generation_source;
static void Auto_BatchChangedLocked(TickType_t generated, uint32_t source)
{
    s_batch_generated_tick = generated;
    s_batch_generation_source = source;
    if (s_batch_open) s_batch_current.pending_changes++;
}
static void Auto_BatchEndLocked(uint32_t outcome, TickType_t now)
{
    uint32_t slot, elapsed;
    if (!s_batch_open) return;
    s_batch_current.end_ms = (uint32_t)now * portTICK_PERIOD_MS;
    s_batch_current.outcome = outcome;
    s_batch_current.pending_rpm = s_heading_pending_rpm;
    elapsed = s_batch_current.end_ms - s_batch_current.start_ms;
    if (elapsed > s_batch_statistics.max_batch_ms) s_batch_statistics.max_batch_ms = elapsed;
    if (outcome == 1U) s_batch_statistics.total_success++;
    else s_batch_statistics.total_interrupted++;
    if (s_batch_count < CHASSIS_BATCH_DIAGNOSTIC_CAPACITY)
    {
        slot = (s_batch_head + s_batch_count++) % CHASSIS_BATCH_DIAGNOSTIC_CAPACITY;
    }
    else
    {
        slot = s_batch_head;
        s_batch_head = (s_batch_head + 1U) % CHASSIS_BATCH_DIAGNOSTIC_CAPACITY;
        s_batch_statistics.overwritten++;
    }
    s_batch_history[slot] = s_batch_current;
    s_batch_open = 0U;
}
static void Auto_BatchSendLocked(uint32_t index, TickType_t now)
{
    uint32_t elapsed;
    if (!s_batch_open)
    {
        ChassisBatchDiagnostic empty = {0};
        s_batch_current = empty;
        s_batch_current.session = g_chassis_auto_session;
        s_batch_current.batch_id = ++s_batch_id;
        s_batch_current.segment = g_chassis_auto_segment;
        s_batch_current.dry_run = s_mode;
        s_batch_current.generation_source = s_batch_generation_source;
        s_batch_current.generated_ms = (uint32_t)s_batch_generated_tick * portTICK_PERIOD_MS;
        s_batch_current.start_ms = (uint32_t)now * portTICK_PERIOD_MS;
        s_batch_current.correction_rpm = s_heading_applied_rpm;
        s_batch_current.base_rpm = s_forward_hold ? s_translation_applied_base : 0U;
        elapsed = s_batch_current.start_ms - s_batch_current.generated_ms;
        if (elapsed > s_batch_statistics.max_queue_ms) s_batch_statistics.max_queue_ms = elapsed;
        s_batch_open = 1U;
    }
    s_batch_current.send_ms[index] = (uint32_t)now * portTICK_PERIOD_MS;
    s_batch_current.sent_mask |= 1UL << index;
}
static void Auto_BatchReplyLocked(uint32_t session, uint32_t index, uint32_t result, TickType_t now)
{
    uint32_t elapsed;
    if (!s_batch_open || s_batch_current.session != session) return;
    s_batch_current.reply_ms[index] = (uint32_t)now * portTICK_PERIOD_MS;
    s_batch_current.result[index] = result;
    elapsed = s_batch_current.reply_ms[index] - s_batch_current.send_ms[index];
    if (elapsed > s_batch_statistics.max_call_ms) s_batch_statistics.max_call_ms = elapsed;
    if (result == 1U) s_batch_current.ack_mask |= 1UL << index;
    else
    {
        s_batch_current.failed_address = index + 1U;
        s_batch_current.io_result = result;
    }
    if (s_batch_current.ack_mask == 15U) Auto_BatchEndLocked(1U, now);
}
#else
#define Auto_BatchChangedLocked(t,s) ((void)0)
#define Auto_BatchEndLocked(o,t) ((void)0)
#define Auto_BatchSendLocked(i,t) ((void)0)
#define Auto_BatchReplyLocked(s,i,r,t) ((void)0)
#endif
uint32_t ChassisAuto_ReadBatchDiagnostic(uint32_t index, ChassisBatchDiagnostic *record,
    ChassisBatchStatistics *statistics)
{
#if APP_IS_DEBUG
    uint32_t found = 0U;
    if (!record || !statistics) return 0U;
    taskENTER_CRITICAL();
    if (index < s_batch_count)
    {
        *record = s_batch_history[(s_batch_head + index) % CHASSIS_BATCH_DIAGNOSTIC_CAPACITY];
        *statistics = s_batch_statistics;
        found = 1U;
    }
    taskEXIT_CRITICAL();
    return found;
#else
    (void)index; (void)record; (void)statistics; return 0U;
#endif
}

volatile ChassisAutoFaultDiagnostic g_chassis_auto_fault_diagnostic;
static uint32_t s_fault_diagnostic_valid;
static void Auto_CutDetailLocked(uint32_t cause, uint32_t detail, uint32_t io, uint32_t address)
{
    if (!s_fault_diagnostic_valid)
    {
        uint32_t i, age, oldest = 0U;
        TickType_t now = xTaskGetTickCount();
        g_chassis_auto_fault_diagnostic.reason = detail;
        g_chassis_auto_fault_diagnostic.state = g_chassis_auto_state;
        g_chassis_auto_fault_diagnostic.io_result = io;
        g_chassis_auto_fault_diagnostic.address = address;
        if(address>=1U && address<=4U) {
            const ChassisDirectionGuard *d=&s_direction_guard[address-1U];
            g_chassis_auto_fault_diagnostic.target_decirpm=d->target_deci;
            g_chassis_auto_fault_diagnostic.measured_decirpm=ZdtEmm_RpmDeci(g_chassis_auto_driver_rpm[address-1U]);
            g_chassis_auto_fault_diagnostic.target_ack_ms=d->ack_ms;
            g_chassis_auto_fault_diagnostic.speed_sample_ms=(uint32_t)s_speed_tick[address-1U]*portTICK_PERIOD_MS;
            g_chassis_auto_fault_diagnostic.reverse_samples=d->reverse_samples;
        }
        g_chassis_auto_fault_diagnostic.command_age_ms = (uint32_t)(now - s_heading_command_tick) * portTICK_PERIOD_MS;
        g_chassis_auto_fault_diagnostic.status_mask = s_status_valid;
        g_chassis_auto_fault_diagnostic.speed_mask = s_speed_valid;
        for (i = 0U; i < 4U; i++)
        {
            age = (uint32_t)(now - s_status_tick[i]) * portTICK_PERIOD_MS;
            if (age > oldest) oldest = age;
            age = (uint32_t)(now - s_speed_tick[i]) * portTICK_PERIOD_MS;
            if (age > oldest) oldest = age;
        }
        g_chassis_auto_fault_diagnostic.feedback_age_ms = oldest;
        g_chassis_auto_fault_diagnostic.tick_ms = (uint32_t)now * portTICK_PERIOD_MS;
        s_fault_diagnostic_valid = 1U;
    }
#if APP_POSITION_DIAGNOSTIC
    if (s_endpoint_index < s_endpoint_count)
        s_endpoints[s_endpoint_index].outcome = 2U;
#endif
    Auto_BatchEndLocked(2U, xTaskGetTickCount());
#if APP_BASELINE40_ACTIVE
    Auto_LateralReset();
#endif
    g_chassis_auto_active = 0U;
    g_chassis_auto_cut_vm = 1U;
    g_chassis_auto_state = CHASSIS_AUTO_FAULT;
    g_chassis_auto_cause = cause;
    g_chassis_auto_result = 2U;
}

static void Auto_CutLocked(uint32_t cause)
{ Auto_CutDetailLocked(cause, 0U, 0U, 0U); }
void ChassisAuto_ReadFaultDiagnostic(ChassisAutoFaultDiagnostic *snapshot)
{
    if (!snapshot) return;
    taskENTER_CRITICAL();
    *snapshot = g_chassis_auto_fault_diagnostic;
    taskEXIT_CRITICAL();
}

#if APP_ZONE2_NAV_MOTION_ENABLE
static TickType_t s_verify_sample_tick[4];
static uint8_t s_verify_nonzero[4];
#endif

static void Auto_EnterLocked(uint32_t state, TickType_t now)
{
#if APP_ZONE2_NAV_MOTION_ENABLE
    if (state == CHASSIS_AUTO_VERIFY_ON) {
        uint32_t i;
        for (i=0U;i<4U;i++) s_verify_nonzero[i]=0U;
    }
#endif
    if (state == CHASSIS_AUTO_STOP) {
        Auto_BatchEndLocked(3U, now);
#if APP_BASELINE40_ACTIVE
        Auto_LateralReset();
#endif
    }
    g_chassis_auto_state = state;
    s_phase_tick = now;
    /* 普通首次批次没有前端发布时间，以选择START时刻为生成边界。 */
    if (state == CHASSIS_AUTO_START && !s_heading_session)
        Auto_BatchChangedLocked(now, 0U);
    s_motor_index = 0U;
    s_monitor_between = 0U;
}

static uint32_t Auto_BaseHealthy(void)
{
    return ((g_rtos_fault == 0U) && (g_safety_fault == 0U) &&
        (g_safety_ready == 1U) && (g_can_guard_ready == 1U) &&
        (g_motion_diag_fault_latched == 0U) &&
        (g_motion_auto_stop_state == MOTION_STOP_IDLE) &&
        (g_motion_auto_stop_cut_vm == 0U) &&
        (g_wheel_test_active == 0U) && (g_wheel_test_cut_vm == 0U)) ? 1U : 0U;
}

/* V11.1.13: strict base health excluding g_can_guard_ready. Hard safety faults
 * still force an immediate VM cut; only the transient CAN-ready dropout is
 * tolerated for a bounded window. Returns 1 when a hard fault is present. */
static uint32_t Auto_HardFaultLocked(void)
{
    return ((g_rtos_fault != 0U) || (g_safety_fault != 0U) ||
        (g_safety_ready != 1U) ||
        (g_motion_diag_fault_latched != 0U) ||
        (g_motion_auto_stop_state != MOTION_STOP_IDLE) ||
        (g_motion_auto_stop_cut_vm != 0U) ||
        (g_wheel_test_active != 0U) || (g_wheel_test_cut_vm != 0U)) ? 1U : 0U;
}
/* Returns 1 only when all hard conditions are healthy AND the CAN-ready grace
 * window has not expired. g_can_guard_ready recovery clears the window. */
static uint32_t Auto_RunHealthyWithGuardGrace(TickType_t now)
{
    if (Auto_HardFaultLocked()) return 0U;
    if (g_can_guard_ready != 1U) {
        if (s_guard_grace_tick == 0U) s_guard_grace_tick = now;
        else if ((TickType_t)(now - s_guard_grace_tick) >=
                 pdMS_TO_TICKS(CHASSIS_GUARD_GRACE_MS)) return 0U;
    } else s_guard_grace_tick = 0U;
    return 1U;
}

static uint32_t Auto_AllStatusSinceLocked(TickType_t now)
{
    uint32_t i;
    if (s_status_valid != 0x0FU) return 0U;
    for (i = 0U; i < 4U; i++)
        if (((TickType_t)(now - s_status_tick[i]) > pdMS_TO_TICKS(CHASSIS_AUTO_FRESH_MS)) ||
            ((TickType_t)(now - s_status_tick[i]) > (TickType_t)(now - s_phase_tick)))
            return 0U;
    return 1U;
}

static uint32_t Auto_AllSpeedSinceLocked(TickType_t now)
{
    uint32_t i;
    if (s_speed_valid != 0x0FU) return 0U;
    for (i = 0U; i < 4U; i++)
        if (((TickType_t)(now - s_speed_tick[i]) > pdMS_TO_TICKS(CHASSIS_AUTO_FRESH_MS)) ||
            ((TickType_t)(now - s_speed_tick[i]) > (TickType_t)(now - s_phase_tick)))
            return 0U;
    return 1U;
}

static uint32_t Auto_ZeroSpeedLocked(void)
{
    uint32_t i;
    for (i = 0U; i < 4U; i++) if (g_chassis_auto_driver_rpm[i] != 0) return 0U;
    return 1U;
}

#if APP_DISTANCE_SCURVE_ACTIVE
/* P目标限幅后，经精确离散的二阶临界阻尼滤波；每次最多更新一次。
 * 对|u|<=C，连续滤波的保守界为|c|<=C、|c'|<=2*C*w、|c''|<=6*C*w*w。
 * prepare在原速度/加速度/jerk总预算中扣除这些余量；整数命令/到距停止另验。 */
#if APP_ROUTE_SPEED_TRIAL_ACTIVE
static uint32_t Auto_RouteTranslationCommands(uint32_t mode,uint32_t base_rpm,
    float correction_rpm,ChassisMotorCommand commands[4])
{
    ChassisWheelSpeeds wheels={{0.0f,0.0f,0.0f,0.0f}};
    float base=(float)base_rpm;
    if(mode>3U || base_rpm<3U || base_rpm>ROUTE_TRIAL_MAX_RPM ||
        !(correction_rpm>=-(float)APP_SPEED_TRIAL160_HEADING_MAX_RPM &&
          correction_rpm<=(float)APP_SPEED_TRIAL160_HEADING_MAX_RPM)) return 0U;
    if(mode==0U || mode==3U) {
        if(mode==3U)base=-base;
        wheels.rpm[0]=wheels.rpm[1]=wheels.rpm[2]=wheels.rpm[3]=base;
    } else {
        float lateral=(mode==1U)?base:-base;
        wheels.rpm[0]=lateral;wheels.rpm[1]=-lateral;
        wheels.rpm[2]=-lateral;wheels.rpm[3]=lateral;
    }
    wheels.rpm[0]-=correction_rpm;wheels.rpm[1]+=correction_rpm;
    wheels.rpm[2]-=correction_rpm;wheels.rpm[3]+=correction_rpm;
    return Chassis_EncodeEmm(&wheels,3000U,commands);
}
#endif
static uint32_t Auto_ProfileFollowRpmLocked(float elapsed, float progress, TickType_t now, float *rpm)
{
    float c = s_route_trial ? ROUTE_TRIAL_FOLLOW_RPM : MotionDistanceFollowRpm(s_distance_max_rpm), w = APP_DISTANCE_SCURVE_FOLLOW_OMEGA;
    float desired = (s_route_trial ? ROUTE_TRIAL_FOLLOW_KP : MotionDistanceFollowKp(s_distance_max_rpm)) *
        (s_distance_reference.position_mm-progress) / s_profile_mm_per_rpm_s;
    TickType_t ticks = (TickType_t)(now-s_profile_follow_tick);
    float value;
    if (!(desired >= -1.0e6f && desired <= 1.0e6f) ||
        !(s_profile_follow_rpm >= -c-0.001f && s_profile_follow_rpm <= c+0.001f) ||
        !(s_profile_follow_rate >= -2.0f*c*w-0.001f && s_profile_follow_rate <= 2.0f*c*w+0.001f)) return 0U;
    if (desired > c) desired = c;
    if (desired < -c) desired = -c;
    if (ticks >= pdMS_TO_TICKS(10U))
    {
        float dt = (float)ticks * portTICK_PERIOD_MS / 1000.0f;
        float y, b, decay;
        /* 调度迟到时不回放多步；较长缺口仍由原源/位置保护处理。 */
        if (dt > 0.1f) dt = 0.1f;
        y = s_profile_follow_rpm-desired;
        b = s_profile_follow_rate+w*y;
        decay = expf(-w*dt);
        value = desired+(y+b*dt)*decay;
        s_profile_follow_rate = (s_profile_follow_rate-w*b*dt)*decay;
        s_profile_follow_rpm = value;
        s_profile_follow_tick = now;
    }
    value = s_distance_reference.speed_mm_s/s_profile_mm_per_rpm_s+s_profile_follow_rpm;
    if (!(value >= -c-0.001f && value <= (float)s_distance_max_rpm+0.001f)) return 0U;
    if (value < 0.0f) value = 0.0f;
    if (value > (float)s_distance_max_rpm) value = (float)s_distance_max_rpm;
    /* 从减速段连续接近，防止取整先变0后再补一脚。仍受原duration+2s截止约束。 */
    if (elapsed >= s_distance_profile.boundary_s[4] &&
        value < (float)APP_DISTANCE_SCURVE_APPROACH_RPM)
        value = (float)APP_DISTANCE_SCURVE_APPROACH_RPM;
    *rpm = value;
    return 1U;
}
#endif

/* 独立时限和反馈检查，CAN停推进时由Safety继续调用 */
#if APP_POSITION_DIAGNOSTIC
static void Auto_DistanceFaultLocked(uint32_t reason)
{ s_distance_fault_reason = reason; Auto_CutDetailLocked(3U,8U,0U,0U); }
static void Auto_DistanceCheckLocked(TickType_t now)
{
    uint32_t i, rpm;
    float mean;
    uint32_t common_ms=0U, oldest_age=0U;
    ChassisPositionEndpoints *base;
    if (!s_distance_mode || s_finish_requested || s_stop_due ||
        (g_chassis_auto_state != CHASSIS_AUTO_RUN
#if APP_DISTANCE_SCURVE_ACTIVE
         && !(s_profile_active && s_run_started && g_chassis_auto_state == CHASSIS_AUTO_START)
#endif
        )) return;
    if (s_endpoint_index >= s_endpoint_count) { Auto_DistanceFaultLocked(1U); return; }
    base = &s_endpoints[s_endpoint_index];
    if (base->start_mask != 15U) { Auto_DistanceFaultLocked(1U); return; }
    if (s_position_valid != 15U)
    {
        if ((TickType_t)(now - s_run_tick) >= pdMS_TO_TICKS(500U)) Auto_DistanceFaultLocked(2U);
        return;
    }
    for (i = 0U; i < 4U; i++)
    {
        uint32_t ms = (uint32_t)s_position_tick[i] * portTICK_PERIOD_MS;
        if ((TickType_t)(now - s_position_tick[i]) >= pdMS_TO_TICKS(400U))
        { Auto_DistanceFaultLocked(3U); return; }
        if (!s_position_history_count[i])
            Auto_PositionRemember(i,base->start_ms[i],0.0f);
        if (ms != s_distance_seen_ms[i])
        {
            int64_t old = (int64_t)s_distance_seen_raw[i], current = (int64_t)s_position.raw[i];
            uint32_t dt = ms - s_distance_seen_ms[i];
            int64_t change;
            if (s_distance_seen_sign[i]) old = -old;
            if (s_position.sign[i]) current = -current;
            change = current - old; if (change < 0) change = -change;
            /* 60RPM等效上限加量化余量：仅跳变诊断，原30RPM保护不变。 */
            if (dt > 2000U || change > (int64_t)dt * (s_route_trial ? ((ROUTE_TRIAL_FEEDBACK_RPM+30U)*65536U+59999U)/60000U :
                    MotionDistanceJumpCountsPerMs(s_translation_mode,s_distance_max_rpm,s_distance_target_mm)) + 512)
            { Auto_DistanceFaultLocked(4U); return; }
            {
                static const int8_t projection[4][4]={{1,1,1,1},{1,-1,-1,1},{-1,1,1,-1},{-1,-1,-1,-1}};
                int64_t start=(int64_t)base->start_raw[i];
                float mm;
                if (s_translation_mode>3U || base->start_sign[i]>1U || s_position.sign[i]>1U)
                { Auto_DistanceFaultLocked(5U); return; }
                if (base->start_sign[i]) start=-start;
                mm=(float)(current-start)*3.14159265358979323846f*g_chassis_geometry.wheel_diameter_mm/65536.0f;
                if (g_chassis_forward_direction[i]) mm=-mm;
                mm*=projection[s_translation_mode][i];
                if(s_route_trial && s_translation_mode==1U && APP_LEFT_TRIM_ACTIVE)
                    mm-=((i==0U || i==3U)?1.0f:-1.0f)*s_position_trim_mm[i];
                Auto_PositionRemember(i,ms,mm);
            }
            s_distance_seen_ms[i] = ms; s_distance_seen_raw[i] = s_position.raw[i];
            s_distance_seen_sign[i] = s_position.sign[i];
        }
    }
    /* 最旧的最新样本是共同时间；其它轮只在历史包围区间内插值。 */
    for (i=0U;i<4U;i++)
    {
        uint32_t age=(uint32_t)(now-s_position_tick[i])*portTICK_PERIOD_MS;
        if (!i || age>oldest_age) { oldest_age=age; common_ms=(uint32_t)s_position_tick[i]*portTICK_PERIOD_MS; }
    }
    mean=0.0f;
    for (i=0U;i<4U;i++)
    {
        float mm;
        if (!Auto_PositionAt(i,common_ms,&mm))
        {
            /* 数据持续更新但历史不相交也不能无限等待。 */
            uint32_t since=s_alignment_seen ? (uint32_t)now*portTICK_PERIOD_MS-s_alignment_ms :
                (uint32_t)(now-s_run_tick)*portTICK_PERIOD_MS;
            if (since>=400U) Auto_DistanceFaultLocked(3U);
            return;
        }
        mean+=mm*0.25f;
    }
    if (!Chassis_CalibrateDistanceMm(s_translation_mode,mean,&mean) ||
        mean < -5.0f || mean < s_distance_progress_mm-5.0f ||
        mean > AUTO_DISTANCE_GOAL_MM+50.0f)
    { Auto_DistanceFaultLocked(5U); return; }
    s_alignment_seen=1U; s_alignment_ms=common_ms;
    s_distance_progress_mm = mean;
#if APP_DISTANCE_SCURVE_ACTIVE
    if (s_profile_active)
    {
        uint32_t result;
        float elapsed = (float)(TickType_t)(now-s_run_tick) * portTICK_PERIOD_MS / 1000.0f;
        float ref_rpm;
        result = MotionProfile_Sample(&s_distance_profile,elapsed,&s_distance_reference);
        if (!result) { Auto_DistanceFaultLocked(8U); return; }
        s_profile_done = (result == MOTION_PROFILE_DONE);
#if APP_BASELINE40_ACTIVE
        if(elapsed>=s_distance_profile.boundary_s[4] && mean>=s_distance_profile.distance_mm-120.0f)
            Auto_TailSnapshotRecordLocked(0U,now);
#endif
        /* 到实际编码目标优先停；参考结束不能冒充实际到距。 */
        if (mean >= s_distance_profile.distance_mm ||
            (s_profile_done && mean >= s_distance_profile.distance_mm-APP_DISTANCE_SCURVE_ARRIVAL_MM))
        {
#if APP_BASELINE40_ACTIVE
            Auto_TailSnapshotRecordLocked(2U,now);
#endif
            s_distance_reached = 1U; s_finish_requested = s_stop_due = 1U;
             return;
        }
        {
            MotionProfileSample observed_reference;
            float observed_elapsed=(float)(uint32_t)(common_ms-(uint32_t)s_run_tick*portTICK_PERIOD_MS)/1000.0f;
            if ((int32_t)(common_ms-(uint32_t)s_run_tick*portTICK_PERIOD_MS)<0) observed_elapsed=0.0f;
            if (!MotionProfile_Sample(&s_distance_profile,observed_elapsed,&observed_reference))
            { Auto_DistanceFaultLocked(8U); return; }
            if (mean-observed_reference.position_mm > APP_DISTANCE_SCURVE_TRACK_MM ||
                observed_reference.position_mm-mean > APP_DISTANCE_SCURVE_TRACK_MM)
            { Auto_DistanceFaultLocked(7U); return; }
            /* 跟随修正使用同一时刻的误差，速度前馈仍按当前时刻推进。 */
            float current_reference=s_distance_reference.position_mm;
            float equivalent_progress=mean+current_reference-observed_reference.position_mm;
            if (!Auto_ProfileFollowRpmLocked(elapsed,equivalent_progress,now,&ref_rpm))
            { Auto_DistanceFaultLocked(8U); return; }
        }
        if (s_profile_done && elapsed >= s_distance_profile.duration_s +
                (float)APP_DISTANCE_SCURVE_FINAL_WAIT_MS/1000.0f)
        { Auto_DistanceFaultLocked(9U); return; }
        if (!(ref_rpm >= -0.001f && ref_rpm <= (float)s_distance_max_rpm+0.001f))
        { Auto_DistanceFaultLocked(8U); return; }
        rpm = (ref_rpm <= 0.0f) ? 0U : (uint32_t)(ref_rpm+0.5f);
        if (rpm > s_distance_max_rpm) rpm = s_distance_max_rpm;
        if (rpm != s_translation_base_rpm) Auto_BatchChangedLocked(now,3U);
        s_translation_base_rpm = rpm;
        return; /* 末端有限接近；到距、源失效、跟随误差及原截止仍优先。 */
    }
#endif
    rpm = Chassis_DistanceRpm(s_distance_target_mm - mean, s_distance_max_rpm);
    if (!rpm)
    {
        s_distance_reached = 1U;
        s_finish_requested = s_stop_due = 1U;
        
    }
    else
    {
        if (rpm != s_translation_base_rpm) Auto_BatchChangedLocked(now, 3U);
        s_translation_base_rpm = rpm;
    }
}
#endif

static void Auto_CheckWheelSpeedLocked(uint32_t i,TickType_t now)
{
    TickType_t run_age=(TickType_t)(now-s_run_tick);
    if(!g_chassis_auto_active || s_mode!=0U || !s_run_started || run_age<pdMS_TO_TICKS(500U) ||
       (g_chassis_auto_state!=CHASSIS_AUTO_START && g_chassis_auto_state!=CHASSIS_AUTO_RUN))return;
            float raw = g_chassis_auto_driver_rpm[i];
            uint32_t speed_limit = (s_forward_hold == 1U) ?
                ((s_translation_mode == 0U) ? APP_FORWARD_HOLD_FEEDBACK_LIMIT_RPM :
                 APP_LATERAL_HOLD_FEEDBACK_LIMIT_RPM) : CHASSIS_AUTO_SPEED_LIMIT_RPM;
#if APP_POSITION_DIAGNOSTIC
            if (s_forward_hold && s_distance_mode)
                speed_limit=s_route_trial ? ROUTE_TRIAL_FEEDBACK_RPM :
                    MotionDistanceFeedbackLimit(s_translation_mode,s_distance_max_rpm,s_distance_target_mm);
#endif
            if (s_turn_brake_trial) speed_limit=APP_TURN_BRAKE_FEEDBACK_RPM;
            TickType_t direction_age = ((s_heading_session == 1U) && (s_forward_hold == 0U)) ?
                (TickType_t)(now - s_heading_update_tick) : run_age;
            /* 不把1RPM量化为0误判为停转；只拒绝明显超速和新采到的反向 */
            if (!(raw >= -(float)speed_limit && raw <= (float)speed_limit))
            { Auto_CutDetailLocked(8U,9U,0U,i+1U); return; }
            if ((direction_age >= pdMS_TO_TICKS(500U)) &&
                ((TickType_t)(now-s_speed_tick[i]) <= direction_age-pdMS_TO_TICKS(500U))) {
                uint32_t endpoint_window=0U,reason;
#if APP_DISTANCE_SCURVE_ACTIVE
                endpoint_window=s_forward_hold && s_distance_mode && s_route_trial && s_profile_active &&
                    !s_finish_requested && !s_stop_due && !s_distance_reached &&
                    s_translation_base_rpm<=2U && AUTO_DISTANCE_GOAL_MM>=100.0f &&
                    s_distance_progress_mm>=AUTO_DISTANCE_GOAL_MM-10.0f &&
                    s_distance_progress_mm<=AUTO_DISTANCE_GOAL_MM &&
                    s_distance_reference.position_mm>=AUTO_DISTANCE_GOAL_MM*0.5f &&
                    s_distance_reference.acceleration_mm_s2<=0.0f;
#endif
                reason=DirectionGuard_Check(&s_direction_guard[i],(uint32_t)now*portTICK_PERIOD_MS,
                    (uint32_t)s_speed_tick[i]*portTICK_PERIOD_MS,ZdtEmm_RpmDeci(raw),endpoint_window);
                if(reason) { Auto_CutDetailLocked(8U,reason,0U,i+1U); return; }
            }
}

#define ZONE2_STATUS_ONE_MISS_MS 650U
/* V12.1: record each wheel status reply once, under the existing lock.
 * Keep s_status and g_can_poll_flags raw for diagnostics. Only bit 2
 * needs two consecutive fresh replies from the same integrated wheel. */
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_MISSION_ENABLE && !APP_ZONE2_CHASSIS_ONLY && !APP_MOTOR_OFFLINE_ONLY
static uint32_t s_stall_pending, s_stall_confirmed;
static void Auto_RecordStall(uint32_t i, uint32_t flags, TickType_t tick)
{
    const uint32_t bit = 1UL << i;
    const TickType_t age = tick - s_status_tick[i];
    if (!(flags & 0x04U)) {
        s_stall_pending &= ~bit;
        s_stall_confirmed &= ~bit;
        return;
    }
    if ((s_status_valid & bit) && (!age || (int32_t)age < 0)) return;
    if ((s_stall_pending & bit) && (s_status_valid & bit) &&
        age <= pdMS_TO_TICKS(ZONE2_STATUS_ONE_MISS_MS))
        s_stall_confirmed |= bit;
    else
        s_stall_confirmed &= ~bit;
    s_stall_pending |= bit;
}
static uint32_t Auto_CheckedFlags(uint32_t i)
{
    return (s_stall_confirmed & (1UL << i)) ? s_status[i] : (s_status[i] & ~0x04U);
}
#define AUTO_RESET_STALL() do { s_stall_pending = s_stall_confirmed = 0U; } while (0)
#define AUTO_MISS_STALL(bit) (s_stall_pending &= ~(bit))
#else
#define Auto_RecordStall(i,flags,tick) ((void)0)
#define Auto_CheckedFlags(i) s_status[i]
#define AUTO_RESET_STALL() ((void)0)
#define AUTO_MISS_STALL(bit) ((void)0)
#endif

#if APP_ZONE2_NAV_ENABLE
#define ZONE2_WHEEL_AGE_MS 130U
#define ZONE2_WHEEL_RETRY_AGE_MS 150U
#define ZONE2_STATUS_AGE_MS 330U
#define ZONE2_SLOT_MS 10U
#define ZONE2_FULL_MASK 15U
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_CHASSIS_ONLY && !APP_MOTOR_OFFLINE_ONLY
#define ZONE2_CONFIRM_STALL 1U
#endif
#if APP_ZONE2_NAV_MOTION_ENABLE
#define ZONE2_STOP_QUIET_MS 300U
#define ZONE2_WHEEL_QUIET_COUNTS 64U
#else
#define ZONE2_STOP_QUIET_MS CHASSIS_AUTO_GAP_MS
#endif
typedef struct {
    ChassisZone2CanStatus report;
    ChassisMotorCommand commands[4];
    uint32_t pending, stop_failure, stop_failure_io, stop_failure_address;
    uint32_t requested_stop; /* Explicit STOP is not a missing navigation zero batch. */
    uint32_t feedback_cursor, status_cursor, quiet_seen, quiet_ms[4];
    uint32_t continued_after_stop, direct_start;
    uint32_t wheel_renewed_mask, wheel_retry;
    uint32_t quiet_count[4], quiet_sign[4];
    uint32_t committed_zero, batch_start_ms, batch_due_ms, next_phase, can_normal;
#if defined(ZONE2_CONFIRM_STALL)
    uint32_t stall_confirmed;
#endif
} AutoZone2;
static AutoZone2 s_nav;

#if defined(ZONE2_CONFIRM_STALL)
static uint32_t Auto_NavConfirmStall(void)
{
    const uint32_t state=g_chassis_auto_state;
    return s_nav.report.run_id && s_nav.report.session==g_chassis_auto_session &&
        ((state>=CHASSIS_AUTO_START && state<=CHASSIS_AUTO_DONE)
#if APP_TEST_MODE == 3U
         || (state==CHASSIS_AUTO_IDLE && s_sequence_continue)
#endif
        );
}
#endif

static uint32_t Auto_NavProtection(uint32_t wheel)
{
    const uint32_t flags=Auto_CheckedFlags(wheel);
#if defined(ZONE2_CONFIRM_STALL)
    if(Auto_NavConfirmStall())
        return !(flags&0x01U) || (flags&0x08U) ||
            ((flags&0x04U) && (s_nav.stall_confirmed&(1UL<<wheel)));
#endif
    return flags&0x0CU;
}
#endif

static void Auto_CheckLocked(TickType_t now)
{
    uint32_t i, state = g_chassis_auto_state;
    TickType_t run_age, run_limit;
    if (g_chassis_auto_active != 1U) return;
    /* V11.1.13: relax only the g_can_guard_ready dropout at QR/station stop
     * transitions with a bounded grace window; real faults still cut at once. */
    if (!Auto_RunHealthyWithGuardGrace(now)) { Auto_CutLocked(2U); return; }
    /* 任务提交中断时撤销会话；正常停车继续由原截止和反馈监督。 */
    if ((s_heading_session == 1U) && (s_finish_requested == 0U) &&
        (s_stop_due == 0U) && (state <= CHASSIS_AUTO_RUN) &&
        ((TickType_t)(now - s_heading_command_tick) >=
         pdMS_TO_TICKS(CHASSIS_HEADING_MAILBOX_MAX_AGE_MS)))
    { Auto_CutDetailLocked(3U,1U,0U,0U); return; }
    if (
#if APP_ZONE2_NAV_MOTION_ENABLE
        !(s_nav.report.run_id && s_nav.report.session==g_chassis_auto_session) &&
#endif
        (TickType_t)(now - s_total_tick) >= pdMS_TO_TICKS((s_distance_mode && s_translation_run_ms>30000U) ? 75000U : CHASSIS_AUTO_TOTAL_MS))
    { Auto_CutLocked(6U); return; }
    if (state <= CHASSIS_AUTO_VERIFY_ON)
    {
        if ((TickType_t)(now - s_total_tick) >= pdMS_TO_TICKS(CHASSIS_AUTO_PREP_MS))
            Auto_CutLocked(6U);
        return;
    }
    for (i = 0U; i < 4U; i++)
    {
        if (((s_status_valid & (1UL << i)) == 0U) ||
            ((s_speed_valid & (1UL << i)) == 0U) ||
            ((TickType_t)(now - s_status_tick[i]) > pdMS_TO_TICKS(CHASSIS_AUTO_FRESH_MS)) ||
            ((TickType_t)(now - s_speed_tick[i]) > pdMS_TO_TICKS(CHASSIS_AUTO_FRESH_MS)))
        { Auto_CutDetailLocked(3U,2U,0U,i+1U); return; }
#if defined(ZONE2_CONFIRM_STALL)
        if (Auto_NavConfirmStall()) {
            if (Auto_NavProtection(i)) { Auto_CutDetailLocked(2U,0U,0U,i+1U); return; }
        } else
#endif
        if ((Auto_CheckedFlags(i) & 0x0DU) != 1U) { Auto_CutLocked(2U); return; }
    }
    /* v1.12.3: settlement has no total wait deadline. */
    /* 从首次正常停车请求计时；停帧未齐则走原VM兜底。 */
    /* STOP still requires all motor acknowledgements; no total wait deadline. */
#if APP_ZONE2_NAV_ENABLE
    if (s_nav.report.run_id && state>=CHASSIS_AUTO_START && state<=CHASSIS_AUTO_SETTLE)
    {
        /* Safety still enforces link/VM health, settlement and the original STOP deadline. */
        if (s_run_started && !s_stop_due && state<=CHASSIS_AUTO_RUN &&
            (uint32_t)now*portTICK_PERIOD_MS-s_nav.batch_start_ms > 160U)
        {
            s_nav.stop_failure=6U;
            /* STOP intent retained without a total-duration timer. */
            s_finish_requested=s_stop_due=1U;
        }
        return;
    }
#endif
    if (!s_run_started || (state == CHASSIS_AUTO_SETTLE)) return;
    /* Pending low-speed reverse remains bounded even while a new batch sends.
     * STOP has its independent, shorter 500ms stop-ACK deadline. */
    if(state==CHASSIS_AUTO_START || state==CHASSIS_AUTO_RUN) {
        for(i=0U;i<4U;i++)if(DirectionGuard_Expired(&s_direction_guard[i],(uint32_t)now*portTICK_PERIOD_MS))
        { Auto_CutDetailLocked(8U,DIRECTION_PERSISTENT,0U,i+1U);return; }
    }
    run_age = (TickType_t)(now - s_run_tick);
    run_limit = pdMS_TO_TICKS((s_forward_hold == 1U) ?
        (s_translation_run_ms + 1000U) :
        ((s_heading_session == 1U) ? CHASSIS_HEADING_RUN_MS : CHASSIS_AUTO_RUN_MS));
    if (run_age >= run_limit)
    {
        if (s_distance_mode) { s_distance_fault_reason = 6U; Auto_CutLocked(6U); return; }
        s_stop_due = 1U;
    }
    /* STOP completion remains evidence-driven. */
    if ((s_mode == 0U) && (state == CHASSIS_AUTO_RUN) &&
        (run_age >= pdMS_TO_TICKS(500U)))
    {
        for (i = 0U; i < 4U; i++)
        {
            Auto_CheckWheelSpeedLocked(i,now);
            if(!g_chassis_auto_active)return;
        }
    }
#if APP_POSITION_DIAGNOSTIC
    Auto_DistanceCheckLocked(now);
#endif
}

void ChassisAuto_Init(void)
{
    uint32_t i;
    ChassisAutoFaultDiagnostic empty_fault = {0};
#if APP_ZONE2_NAV_ENABLE
    AutoZone2 empty_nav = {0};
    s_nav = empty_nav;
#endif
    g_chassis_auto_fault_diagnostic = empty_fault; s_fault_diagnostic_valid = 0U;
#if APP_BASELINE40_ACTIVE
    Auto_LateralReset();
#endif
    g_chassis_auto_request = 0U;
    g_chassis_auto_dry_run = g_chassis_auto_mode = 1U;
    g_chassis_auto_state = CHASSIS_AUTO_IDLE;
    g_chassis_auto_segment = g_chassis_auto_active = g_chassis_auto_cut_vm = 0U;
    g_chassis_auto_session = g_chassis_auto_result = g_chassis_auto_cause = 0U;
    g_chassis_auto_io_result = g_chassis_auto_last_address = 0U;
    s_vm_requested = s_used = s_mode = 0U;
    for(i=0U;i<4U;i++)DirectionGuard_Reset(&s_direction_guard[i]);
#if APP_POSITION_DIAGNOSTIC
    {
        ChassisOdometrySamples empty={0}; s_odometry_samples=empty;
    }
    Auto_PositionReset(0U);
#endif
#if APP_TEST_MODE == 3U
    s_sequence_hold = s_sequence_continue = 0U;
#endif
    s_finish_requested = 0U;
    
    s_heading_session = 0U;
    s_turn_brake_trial = 0U;
    s_forward_hold = 0U;s_route_trial=0U; s_distance_mode = s_distance_reached = s_distance_fault_reason = 0U;
    s_translation_mode = 0U;
    s_heading_initial_rpm = s_heading_pending_rpm = s_heading_applied_rpm = 0;
    s_heading_update_tick = 0U;
    s_heading_command_tick = 0U;
#if APP_DISTANCE_SCURVE_ACTIVE
    s_profile_active = s_profile_done = 0U;
    s_profile_follow_rpm = s_profile_follow_rate = 0.0f; s_profile_follow_tick = 0U;
#endif
#if APP_IS_DEBUG
    {
        ChassisBatchStatistics empty = {0};
        s_batch_statistics = empty;
        s_batch_count = s_batch_head = s_batch_id = s_batch_open = 0U;
        s_batch_generated_tick = 0U; s_batch_generation_source = 0U;
    }
#endif
    s_motor_index = s_monitor_cursor = s_monitor_between = 0U;
    s_status_valid = s_speed_valid = s_run_started = s_stop_due = 0U;
    AUTO_RESET_STALL();
    s_total_tick = s_phase_tick = s_run_tick = 0U;
    s_guard_grace_tick = 0U;
    for (i = 0U; i < 3U; i++) g_chassis_auto_start_mask[i] = g_chassis_auto_stop_mask[i] = 0U;
    for (i = 0U; i < 4U; i++)
    { s_status[i] = 0U; s_status_tick[i] = s_speed_tick[i] = 0U; g_chassis_auto_driver_rpm[i] = 0; }
}

/* 基础命令只写局部缓冲，允许在中断开启时预计算。 */
static uint32_t Auto_PrepareBasicCommands(ChassisMotorCommand commands[3][CHASSIS_WHEEL_COUNT])
{
    uint32_t i, j;
    for (i = 0U; i < 3U; i++)
    {
        if (!Chassis_BasicTestCommands(&g_chassis_geometry, i, commands[i])) return 0U;
        for (j = 0U; j < CHASSIS_WHEEL_COUNT; j++)
            commands[i][j].speed_raw = (uint16_t)(ZDT_EMM_RPM_TO_RAW*CHASSIS_AUTO_TARGET_RPM);
#if APP_HWT_TURN_TEST && APP_HWT_TURN_CLOCKWISE
        if (i == 2U)
            for (j = 0U; j < CHASSIS_WHEEL_COUNT; j++) commands[i][j].direction ^= 1U;
#endif
    }
    return 1U;
}
/* 保留原启动门禁和初始化，仅在短锁内复制预计算结果。 */
static uint32_t Auto_BeginPreparedBasicLocked(uint32_t dry_run,
    const ChassisMotorCommand *commands)
{
    uint32_t i, j, accepted = 0U;
    if ((dry_run <= 1U) && s_vm_requested && !s_used && !g_chassis_auto_active &&
        !g_chassis_auto_cut_vm && Auto_BaseHealthy())
    {
        if (commands != NULL)
            for (i = 0U; i < 3U; i++)
                for (j = 0U; j < CHASSIS_WHEEL_COUNT; j++) s_commands[i][j] = commands[i * CHASSIS_WHEEL_COUNT + j];
        ChassisAutoFaultDiagnostic empty_fault = {0};
        g_chassis_auto_fault_diagnostic = empty_fault; s_fault_diagnostic_valid = 0U;
#if APP_BASELINE40_ACTIVE
        Auto_LateralReset();
#endif
        s_used = 1U; s_mode = dry_run; g_chassis_auto_mode = dry_run;
        g_chassis_auto_session++;
        for(i=0U;i<4U;i++)DirectionGuard_Reset(&s_direction_guard[i]);
        Auto_BatchChangedLocked(xTaskGetTickCount(), 0U);
#if APP_POSITION_DIAGNOSTIC
        Auto_PositionReset(g_chassis_auto_session);
#endif
        g_chassis_auto_segment = CHASSIS_AUTO_FIRST_SEGMENT;
        g_chassis_auto_result = g_chassis_auto_cause = 0U;
        s_total_tick = xTaskGetTickCount();
        s_finish_requested = 0U;
        
        s_heading_session = 0U;
    s_turn_brake_trial = 0U;
#if APP_DISTANCE_SCURVE_ACTIVE
        s_profile_active = s_profile_done = 0U;
        s_profile_follow_rpm = s_profile_follow_rate = 0.0f; s_profile_follow_tick = 0U;
#endif
        s_forward_hold = 0U;s_route_trial=0U; s_distance_mode = s_distance_reached = s_distance_fault_reason = 0U;
        s_translation_mode = 0U;
        s_heading_initial_rpm = s_heading_pending_rpm = s_heading_applied_rpm = 0;
        s_heading_update_tick = 0U;
        s_heading_command_tick = 0U;
        s_status_valid = s_speed_valid = s_run_started = s_stop_due = 0U;
        AUTO_RESET_STALL();
        s_monitor_cursor = 0U;
        s_guard_grace_tick = 0U;
        for (i = 0U; i < 3U; i++) g_chassis_auto_start_mask[i] = g_chassis_auto_stop_mask[i] = 0U;
        g_chassis_auto_active = 1U;
#if APP_TEST_MODE == 3U
        /* 后续段保持使能，只重新核对零速/状态，不重复失能和使能。 */
        Auto_EnterLocked(s_sequence_continue ? CHASSIS_AUTO_VERIFY_ON :
                         CHASSIS_AUTO_DISABLE, s_total_tick);
        s_sequence_continue = 0U;
#else
        Auto_EnterLocked(CHASSIS_AUTO_DISABLE, s_total_tick);
#endif
        accepted = 1U;
    }
    if (!accepted) g_chassis_auto_result = 9U;
    return accepted;
}
uint32_t ChassisAuto_Begin(uint32_t dry_run)
{
    ChassisMotorCommand commands[3][CHASSIS_WHEEL_COUNT];
    uint32_t prepared = Auto_PrepareBasicCommands(commands), accepted;
    taskENTER_CRITICAL();
    if (prepared) accepted = Auto_BeginPreparedBasicLocked(dry_run, &commands[0][0]);
    else { g_chassis_auto_result = 9U; accepted = 0U; }
    taskEXIT_CRITICAL();
    return accepted;
}

void ChassisAuto_SafetyUpdate(uint32_t vm_request)
{
    taskENTER_CRITICAL();
    s_vm_requested = (vm_request == 1U) ? 1U : 0U;
    if (!s_vm_requested)
    {
        Auto_BatchEndLocked(3U, xTaskGetTickCount());
#if APP_BASELINE40_ACTIVE
        Auto_LateralReset();
#endif
#if APP_POSITION_DIAGNOSTIC
        s_position_valid = s_position_due = 0U;
#endif
        if (g_chassis_auto_active)
        {
#if APP_POSITION_DIAGNOSTIC
            if (s_endpoint_index < s_endpoint_count) s_endpoints[s_endpoint_index].outcome = 2U;
#endif
            g_chassis_auto_state = CHASSIS_AUTO_CANCELLED; g_chassis_auto_result = 3U;
        }
        g_chassis_auto_active = g_chassis_auto_cut_vm = 0U;
        s_used = 0U;
#if APP_TEST_MODE == 3U
        s_sequence_hold = s_sequence_continue = 0U;
#endif
    }
    else Auto_CheckLocked(xTaskGetTickCount());
    taskEXIT_CRITICAL();
}

#if APP_TEST_MODE == 3U
/* 整组许可只在首次闲置申请；故障/取消后的组不能从这里重开。 */
/* Only a normally completed, zero-speed, powered-off sequence may be reused.
 * This never clears a fault/cancelled result or any global fault latch. */
void ChassisAuto_ReportIdleSpeed(uint32_t index,float rpm,uint32_t tick)
{
    if(index>=4U || g_chassis_auto_active || !StartupAxes_Holding())return;
    taskENTER_CRITICAL();
    g_chassis_auto_driver_rpm[index]=rpm;s_speed_tick[index]=(TickType_t)tick;s_speed_valid|=1UL<<index;
    taskEXIT_CRITICAL();
}
uint32_t ChassisAuto_RearmCompleted(uint32_t expected_session)
{
    uint32_t accepted=0U,i,fresh=1U;PowerCommandStatus power;
    taskENTER_CRITICAL();Power_ReadCommandStatus(&power);
    for(i=0U;i<4U;i++)if(!(s_speed_valid&(1UL<<i)) || xTaskGetTickCount()-s_speed_tick[i]>pdMS_TO_TICKS(1000U))fresh=0U;
    if(fresh && expected_session==g_chassis_auto_session && !s_vm_requested && !s_used &&
       !s_sequence_hold && !g_chassis_auto_active && !g_chassis_auto_cut_vm && (!power.active || StartupAxes_Holding()) &&
       g_chassis_auto_state==CHASSIS_AUTO_DONE && g_chassis_auto_result==1U &&
       !g_chassis_auto_cause && g_chassis_auto_segment<3U &&
       g_chassis_auto_stop_mask[g_chassis_auto_segment]==15U &&
       Auto_ZeroSpeedLocked() && !s_fault_diagnostic_valid &&
       !g_rtos_fault && !g_safety_fault && !g_can_ctrl_fault_latched &&
       !g_motion_diag_fault_latched && !g_motion_auto_stop_cut_vm &&
       !g_wheel_test_active && !g_wheel_test_cut_vm) {
        g_chassis_auto_state=CHASSIS_AUTO_IDLE;g_chassis_auto_result=0U;
        s_sequence_continue=0U;accepted=1U;
    }
    taskEXIT_CRITICAL();return accepted;
}
uint32_t ChassisAuto_BeginSequence(void)
{
    uint32_t accepted = 0U;
    taskENTER_CRITICAL();
    if (!s_sequence_hold && !s_vm_requested && !s_used &&
        !g_chassis_auto_active && !g_chassis_auto_cut_vm &&
        (g_chassis_auto_state == CHASSIS_AUTO_IDLE) &&
        !g_chassis_auto_result && !g_rtos_fault && !g_safety_fault &&
        !g_can_ctrl_fault_latched)
    { s_sequence_hold = 1U; s_sequence_continue = 0U; accepted = 1U; }
    taskEXIT_CRITICAL();
    return accepted;
}
/* 仅释放已成功停稳且仍上电的本组会话，不清故障，不重新初始化。 */
uint32_t ChassisAuto_ReleaseCompleted(uint32_t session)
{
    uint32_t accepted = 0U;
    PowerCommandStatus power;
    taskENTER_CRITICAL();
    Power_ReadCommandStatus(&power);
    if (s_sequence_hold && (session == g_chassis_auto_session) &&
        s_vm_requested && s_used && !g_chassis_auto_active &&
        !g_chassis_auto_cut_vm && (power.active == 1U) && Auto_BaseHealthy() &&
        (g_chassis_auto_state == CHASSIS_AUTO_DONE) &&
        (g_chassis_auto_result == 1U) && (g_chassis_auto_cause == 0U) &&
        (g_chassis_auto_stop_mask[2] == 0x0FU) && Auto_ZeroSpeedLocked() &&
        !g_can_ctrl_fault_latched)
    {
        s_sequence_continue = 1U;
        s_used = 0U;
        g_chassis_auto_result = 0U;
        g_chassis_auto_state = CHASSIS_AUTO_IDLE;
        accepted = 1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}
#endif

void ChassisAuto_Abort(void)
{
    taskENTER_CRITICAL();
    if (g_chassis_auto_active) Auto_CutLocked(9U);
    taskEXIT_CRITICAL();
}

#if APP_POSITION_DIAGNOSTIC
/* 仅从原零速准备/停稳条件成立的分支调用，每次最多一轮位置事务。
 * 下一轮仍重新检查原状态、零速与截止，不延长原有保护。 */
static uint32_t Auto_EndpointStep(uint32_t session, uint32_t end)
{
    uint32_t i, mask, result, state, index;
    uint8_t sign = 0U;
    uint32_t raw = 0U;
    CanRxMsg reply = {0};
    taskENTER_CRITICAL();
    index = s_endpoint_index;
    if (index >= s_endpoint_count || !s_heading_session)
    { taskEXIT_CRITICAL(); return 0U; }
    state = end ? CHASSIS_AUTO_SETTLE : CHASSIS_AUTO_VERIFY_ON;
    if (session != g_chassis_auto_session || !g_chassis_auto_active ||
        g_chassis_auto_state != state || !s_vm_requested)
    { taskEXIT_CRITICAL(); return 0U; }
    mask = end ? s_endpoints[index].end_mask : s_endpoints[index].start_mask;
    if (mask == 15U)
    {
        TickType_t now = xTaskGetTickCount();
        uint32_t first = end ? s_endpoints[index].end_ms[0] : s_endpoints[index].start_ms[0];
        if ((uint32_t)(now * portTICK_PERIOD_MS - first) >= CHASSIS_AUTO_FRESH_MS)
        { Auto_CutDetailLocked(3U,3U,0U,0U); taskEXIT_CRITICAL(); return 1U; }
        taskEXIT_CRITICAL(); return 0U;
    }
    for (i = 0U; i < 4U; i++) if (!(mask & (1UL << i))) break;
    taskEXIT_CRITICAL();
    result = CAN1_ReadPosition((uint8_t)(i + 1U), &reply, &sign, &raw);
    taskENTER_CRITICAL();
    if (session == g_chassis_auto_session && g_chassis_auto_active &&
        g_chassis_auto_state == state && s_vm_requested)
    {
        uint32_t ms = (uint32_t)xTaskGetTickCount() * portTICK_PERIOD_MS;
        Auto_OdometrySample(i,result,sign,raw,ms);
        if (result != 1U) Auto_CutDetailLocked(3U,4U,result,i+1U);
        else if (end)
        {
            s_endpoints[index].end_sign[i] = sign;
            s_endpoints[index].end_raw[i] = raw;
            s_endpoints[index].end_ms[i] = ms;
            s_endpoints[index].end_mask |= 1UL << i;
        }
        else
        {
            s_endpoints[index].start_sign[i] = sign;
            s_endpoints[index].start_raw[i] = raw;
            s_endpoints[index].start_ms[i] = ms;
            s_endpoints[index].start_mask |= 1UL << i;
        }
    }
    taskEXIT_CRITICAL(); return 1U;
}
#endif

uint32_t ChassisAuto_ReadPositionEndpoints(uint32_t index, ChassisPositionEndpoints *record)
{
    if (record == NULL) return 0U;
#if APP_POSITION_DIAGNOSTIC
    taskENTER_CRITICAL();
    if (index >= s_endpoint_count)
    { taskEXIT_CRITICAL(); return 0U; }
    *record = s_endpoints[index];
    taskEXIT_CRITICAL(); return 1U;
#else
    (void)index;
    return 0U;
#endif
}

#if APP_POSITION_DIAGNOSTIC
/* 仅RUN插入一次有界只读事务；准备、改速、STOP和SETTLE不插入。
 * 状态/速度未齐或任一超过500ms时跳过，原1000ms保护不放宽。 */
static uint32_t Auto_PositionMonitor(uint32_t session)
{
    uint32_t i, result, moving, oldest;
    uint8_t sign = 0U;
    uint32_t raw = 0U;
    TickType_t now;
    CanRxMsg reply = {0};
    taskENTER_CRITICAL();
    i = s_position_due;
    s_position_due = 0U;
    now = xTaskGetTickCount();
    moving = (g_chassis_auto_state == CHASSIS_AUTO_RUN) ||
        g_chassis_auto_state==CHASSIS_AUTO_VERIFY_ON || g_chassis_auto_state==CHASSIS_AUTO_VERIFY_OFF ||
        g_chassis_auto_state==CHASSIS_AUTO_SETTLE ||
        ((s_distance_mode || s_heading_session) && s_run_started && g_chassis_auto_state == CHASSIS_AUTO_START);
    /* 调速串行下发期间仍在运动：在原monitor槽优先补最旧的位置，
     * 避免反复纠偏让某轮饿死；400ms时效不放宽。 */
    oldest = 0U;
    if (moving)
        for (result = 0U; result < 4U; result++)
        {
            uint32_t age = (uint32_t)(TickType_t)(now - s_position_tick[result]);
            if (!(s_position_valid & (1UL << result))) { i = result + 1U; break; }
            if (age >= pdMS_TO_TICKS(100U) && age > oldest)
            { oldest = age; i = result + 1U; }
        }
    if (!i || session != g_chassis_auto_session || !g_chassis_auto_active ||
        !moving || (g_chassis_auto_state!=CHASSIS_AUTO_SETTLE && (s_stop_due || s_finish_requested)) ||
        s_status_valid != 15U || s_speed_valid != 15U || !Auto_BaseHealthy())
    { taskEXIT_CRITICAL(); return 0U; }
    for (result = 0U; result < 4U; result++)
        if ((TickType_t)(now - s_status_tick[result]) >= pdMS_TO_TICKS(500U) ||
            (TickType_t)(now - s_speed_tick[result]) >= pdMS_TO_TICKS(500U))
        { taskEXIT_CRITICAL(); return 0U; }
    i--;
    taskEXIT_CRITICAL();
    result = CAN1_ReadPosition((uint8_t)(i + 1U), &reply, &sign, &raw);
    taskENTER_CRITICAL();
    if (session == g_chassis_auto_session && g_chassis_auto_active &&
        ((g_chassis_auto_state == CHASSIS_AUTO_RUN) ||
         ((s_distance_mode || s_heading_session) && s_run_started && g_chassis_auto_state == CHASSIS_AUTO_START) ||
         g_chassis_auto_state==CHASSIS_AUTO_VERIFY_ON || g_chassis_auto_state==CHASSIS_AUTO_VERIFY_OFF ||
         g_chassis_auto_state==CHASSIS_AUTO_SETTLE) && s_vm_requested)
    {
        Auto_OdometrySample(i,result,sign,raw,(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS);
        s_position.result[i] = result;
        s_position.sequence++;
        if (result == 1U)
        {
            s_position.sign[i] = sign; s_position.raw[i] = raw;
            s_position_tick[i] = xTaskGetTickCount();
            if(s_route_trial && s_translation_mode==1U && APP_LEFT_TRIM_ACTIVE)
            {
                Auto_LeftTrimAdvance((uint32_t)s_position_tick[i]*portTICK_PERIOD_MS);
                s_position_trim_mm[i]=s_left_trim_mm;
            }
            s_position_valid |= 1UL << i;
        }
        else
        {
            s_position_valid &= ~(1UL << i);
            Auto_CutDetailLocked(3U,5U,result,i+1U); /* 新增查询失败也停止，不掩盖通信异常。 */
        }
    }
    taskEXIT_CRITICAL();
    return 1U;
}
#endif

void ChassisAuto_ReadOdometrySamples(ChassisOdometrySamples *samples)
{
    if(!samples) return;
    taskENTER_CRITICAL();
#if APP_POSITION_DIAGNOSTIC
    *samples=s_odometry_samples;
#else
    { ChassisOdometrySamples empty={0}; *samples=empty; }
#endif
    taskEXIT_CRITICAL();
}

/* Only inactive, powered, successful gaps/preparation; one bounded CAN transaction. */
void ChassisAuto_OdometryPoll(void)
{
    uint32_t i=0U,j,oldest=0U,result,session,now;
    uint8_t sign=0U;uint32_t raw=0U;CanRxMsg reply={0};PowerCommandStatus power;
    taskENTER_CRITICAL();Power_ReadCommandStatus(&power);
    if(g_chassis_auto_active || !s_vm_requested || !power.active || !Auto_BaseHealthy() ||
       g_chassis_auto_cut_vm || (g_chassis_auto_result && g_chassis_auto_result!=1U))
    {taskEXIT_CRITICAL();return;}
    session=g_chassis_auto_session;now=(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS;
    for(j=0U;j<4U;j++) {
        uint32_t age=now-s_odometry_samples.ms[j];
        if(!(s_odometry_samples.mask&(1UL<<j))) {i=j;oldest=400U;break;}
        if(age>oldest){oldest=age;i=j;}
    }
    if(oldest<40U){taskEXIT_CRITICAL();return;}
    taskEXIT_CRITICAL();
    result=CAN1_ReadPosition((uint8_t)(i+1U),&reply,&sign,&raw);
    taskENTER_CRITICAL();Power_ReadCommandStatus(&power);
    if(session==g_chassis_auto_session && !g_chassis_auto_active && s_vm_requested && power.active && Auto_BaseHealthy()) {
        Auto_OdometrySample(i,result,sign,raw,(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS);
        if(result!=1U) {g_chassis_auto_cut_vm=1U;g_chassis_auto_cause=3U;}
    }
    taskEXIT_CRITICAL();
}

uint32_t ChassisAuto_ReadPositions(ChassisPositionSnapshot *snapshot)
{
    ChassisPositionSnapshot value = {0};
    uint32_t i;
    if (snapshot == NULL) return 0U;
    taskENTER_CRITICAL();
#if APP_POSITION_DIAGNOSTIC
    {
        TickType_t now = xTaskGetTickCount();
        PowerCommandStatus power;
        Power_ReadCommandStatus(&power);
        value = s_position;
        value.enabled = 1U; value.vm_active = power.active;
        value.valid_mask = 0U;
        for (i = 0U; i < 4U; i++)
        {
            value.sample_ms[i] = (uint32_t)s_position_tick[i] * portTICK_PERIOD_MS;
            value.age_ms[i] = 0xFFFFFFFFU;
            if ((s_position_valid & (1UL << i)) && s_vm_requested && power.active &&
                value.session == g_chassis_auto_session && !g_chassis_auto_cut_vm &&
                !g_rtos_fault && !g_safety_fault && !g_can_ctrl_fault_latched)
            {
                value.age_ms[i] = (uint32_t)(TickType_t)(now - s_position_tick[i]) * portTICK_PERIOD_MS;
                if (value.age_ms[i] < CHASSIS_AUTO_FRESH_MS) value.valid_mask |= 1UL << i;
            }
        }
    }
#else
    for (i = 0U; i < 4U; i++) value.age_ms[i] = 0xFFFFFFFFU;
#endif
    taskEXIT_CRITICAL();
    *snapshot = value;
    return 1U;
}

static void Auto_Monitor(uint32_t session)
{
    uint32_t cursor = s_monitor_cursor, i = cursor / 2U, result;
    uint32_t is_speed = cursor & 1U;
    CAN1_EmmSystemFeedback feedback;
    CanRxMsg reply = {0};
#if APP_POSITION_DIAGNOSTIC
    PowerCommandStatus power_before;
    uint32_t position_eligible=0U;
    if (Auto_PositionMonitor(session)) return;
    if (is_speed)
    {
        taskENTER_CRITICAL();
        Power_ReadCommandStatus(&power_before);
        position_eligible=(session==g_chassis_auto_session && g_chassis_auto_active &&
            !s_mode && s_vm_requested && power_before.active &&
            !g_chassis_auto_cut_vm && Auto_BaseHealthy());
        taskEXIT_CRITICAL();
    }
#endif
    if (is_speed) result = CAN1_ReadEmmSystemFeedback((uint8_t)(i + 1U), &reply, &feedback);
    else result = CAN1_ReadStatus((uint8_t)(i + 1U), &reply);
    taskENTER_CRITICAL();
    if ((session == g_chassis_auto_session) && g_chassis_auto_active)
    {
        g_chassis_auto_last_address = i + 1U; g_chassis_auto_io_result = result;
        if (result != 1U)
        {
            if (is_speed) s_speed_valid &= ~(1UL << i);
            else { s_status_valid &= ~(1UL << i); g_can_poll_result[i] = result; }
            Auto_CutDetailLocked(3U,6U,result,i+1U);
        }
        else if (is_speed)
        {
            g_chassis_auto_driver_rpm[i] = (float)feedback.speed_decirpm * 0.1f;
            s_speed_tick[i] = xTaskGetTickCount(); s_speed_valid |= 1UL << i;
            /* Validate each fresh sample immediately, including while a batch
             * is being sent; RUN-only polling could miss a short reversal. */
            Auto_CheckWheelSpeedLocked(i,s_speed_tick[i]);
            if(!g_chassis_auto_active) { taskEXIT_CRITICAL();return; }
#if APP_POSITION_DIAGNOSTIC
            if (position_eligible && feedback.valid && feedback.address==i+1U &&
                !s_mode && s_vm_requested && !g_chassis_auto_cut_vm && Auto_BaseHealthy())
            {
                PowerCommandStatus power_after;
                uint32_t now_ms=(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS;
                Power_ReadCommandStatus(&power_after);
                if (power_after.active && power_after.enable_count==power_before.enable_count &&
                    (int32_t)(feedback.reply_ms-feedback.request_ms)>=0 &&
                    (int32_t)(now_ms-feedback.reply_ms)>=0 &&
                    (!(s_odometry_samples.mask&(1UL<<i)) ||
                     (int32_t)(feedback.reply_ms-s_odometry_samples.ms[i])>0))
                    Auto_OdometrySample(i,1U,feedback.position_sign,feedback.position_counts,feedback.reply_ms);
            }
            s_position_due = i + 1U;
#endif
        }
        else
        {
            TickType_t status_now = xTaskGetTickCount();
            Auto_RecordStall(i, reply.Data[1], status_now);
            s_status[i] = reply.Data[1]; s_status_tick[i] = status_now;
            s_status_valid |= 1UL << i;
            g_can_poll_result[i] = 1U; g_can_poll_flags[i] = reply.Data[1];
            g_can_poll_tick[i] = s_status_tick[i]; g_can_poll_count[i]++;
            if ((Auto_CheckedFlags(i) & 0x0CU) != 0U) Auto_CutLocked(2U);
        }
        s_monitor_cursor = (cursor + 1U) % 8U;
    }
    taskEXIT_CRITICAL();
}

/* 仅CAN任务调用：一轮至多一笔有界交易，不在临界区内等待 */
void ChassisAuto_CanStep(void)
{
    uint32_t state, session, index, result, expected, i;
    float effective_heading;
    TickType_t now;
    CanRxMsg reply = {0};
#if APP_BASELINE40_ACTIVE
    AppOdometryBaseline40 lateral_od;
    AppHeadingSource lateral_heading={0};
    uint32_t lateral_session=g_chassis_auto_session, lateral_begin=s_lateral_begin_ms;
    uint32_t lateral_valid,lateral_heading_ready,lateral_now_ms;
    float lateral_target,lateral_ff_per_rpm=0.0f;
    int32_t lateral_deci=s_lateral_applied_deci, heading_deci=0;
    AppOdometry_ReadBaseline40(&lateral_od);
    lateral_heading_ready=App_HeadingSourceRead(&lateral_heading);
    lateral_now_ms=(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS;
    lateral_target=Auto_LateralTarget(&lateral_od,lateral_begin,lateral_now_ms,&lateral_valid);
    if(lateral_valid) lateral_ff_per_rpm=Auto_LateralFeedforwardPerRpm(&lateral_od,
        &lateral_heading,lateral_heading_ready,lateral_now_ms);
#endif
    taskENTER_CRITICAL();
    now = xTaskGetTickCount(); Auto_CheckLocked(now);
    if (!g_chassis_auto_active) {
#if APP_BASELINE40_ACTIVE
        Auto_LateralReset();
#endif
        taskEXIT_CRITICAL(); return;
    }
    state = g_chassis_auto_state; session = g_chassis_auto_session;
#if APP_BASELINE40_ACTIVE
    if(s_stop_due || s_finish_requested || state==CHASSIS_AUTO_STOP) {
        s_lateral_vy=0.0f; s_lateral_tick_valid=0U; s_lateral_applied_deci=0;
    }
    if(s_lateral_enabled && !s_stop_due && !s_finish_requested &&
       (state==CHASSIS_AUTO_RUN || (state==CHASSIS_AUTO_START &&
        s_motor_index==0U && s_monitor_between==0U))) {
        if(lateral_session!=session || lateral_begin!=s_lateral_begin_ms ||
           (int32_t)(lateral_od.reference_set_ms-s_lateral_begin_ms)<0 ||
           (uint32_t)now*portTICK_PERIOD_MS-lateral_od.pose.sample_ms>=ODOM_WHEEL_MAX_AGE_MS)
            lateral_valid=0U;
        lateral_now_ms=(uint32_t)now*portTICK_PERIOD_MS;
        if(!Auto_LateralHeadingFresh(&lateral_heading,lateral_heading_ready,lateral_now_ms))
            lateral_ff_per_rpm=0.0f;
        if(lateral_valid) {
            lateral_target+=(float)s_translation_base_rpm*lateral_ff_per_rpm;
            lateral_target=(lateral_target>=-FLT_MAX && lateral_target<=FLT_MAX) ?
                Auto_LateralClamp(lateral_target,12.1f):0.0f;
        } else lateral_target=0.0f;
        if(!Auto_LateralStepLocked((uint32_t)now*portTICK_PERIOD_MS,lateral_target,
                s_heading_pending_rpm,&heading_deci,&lateral_deci))
        { Auto_CutLocked(8U); taskEXIT_CRITICAL(); return; }
    }
#endif
    effective_heading = s_heading_pending_rpm;
#if APP_DISTANCE_SCURVE_ACTIVE
    if (s_profile_active && s_route_trial) {
        float route_limit=(float)s_translation_base_rpm;
        if(route_limit>(float)APP_SPEED_TRIAL160_HEADING_MAX_RPM)
            route_limit=(float)APP_SPEED_TRIAL160_HEADING_MAX_RPM;
        effective_heading=s_heading_pending_rpm;
        if(effective_heading>route_limit)effective_heading=route_limit;
        if(effective_heading < -route_limit)effective_heading=-route_limit;
    } else if (s_profile_active && !Chassis_ProfileCorrectionRpm(s_translation_base_rpm,
            s_heading_pending_rpm,&effective_heading))
    { Auto_CutLocked(8U); taskEXIT_CRITICAL(); return; }
#endif
#if APP_BASELINE40_ACTIVE
    if(s_lateral_enabled && (state==CHASSIS_AUTO_RUN || (state==CHASSIS_AUTO_START &&
        s_motor_index==0U && s_monitor_between==0U))) effective_heading=(float)heading_deci*0.1f;
#endif
/* 仅在整组边界接纳新目标，避免一组四轮混入两个不同轮速。 */
    if ((s_heading_session == 1U) && (s_stop_due == 0U) &&
        (s_finish_requested == 0U) &&
        ((state == CHASSIS_AUTO_RUN) ||
         ((state == CHASSIS_AUTO_START) && (s_motor_index == 0U) &&
          (s_monitor_between == 0U))) &&
        ((effective_heading != s_heading_applied_rpm) ||
         (s_distance_mode && s_translation_base_rpm != s_translation_applied_base)
#if APP_BASELINE40_ACTIVE
         || (s_lateral_enabled && lateral_deci!=s_lateral_applied_deci)
#endif
         ))
    {
#if APP_BASELINE40_ACTIVE
        if(s_lateral_enabled) {
            if(!Chassis_Baseline40Commands(s_translation_base_rpm,heading_deci,lateral_deci,s_commands[2]))
            { Auto_CutLocked(8U); taskEXIT_CRITICAL(); return; }
            if(lateral_deci!=s_lateral_applied_deci) Auto_BatchChangedLocked(now,3U);
            s_lateral_applied_deci=lateral_deci;
        } else
#endif
        if (((s_forward_hold == 1U) ?
#if APP_DISTANCE_SCURVE_ACTIVE
            (s_profile_active ? (
#if APP_BASELINE40_ACTIVE && APP_RIGHT40_FORWARD_TRIM_ENABLE
                ((g_debug_plan_id==DEBUG_PLAN_RIGHT210_40 || g_debug_plan_id==DEBUG_PLAN_RIGHT150_40 || g_debug_plan_id==DEBUG_PLAN_RIGHT30_40) &&
                s_translation_mode==2U && !s_route_trial &&
                AppDebugPlan40Allowed(g_debug_plan_id,s_translation_mode,s_distance_max_rpm,s_distance_target_mm)) ?
                Chassis_Right40ForwardCommands(s_translation_base_rpm,effective_heading,s_commands[2]) :
#endif
#if APP_BASELINE40_ACTIVE && APP_LEFT40_DRIFT_TRIM_ENABLE
                ((g_debug_plan_id==DEBUG_PLAN_LEFT210_40 || g_debug_plan_id==DEBUG_PLAN_LEFT150_40 || g_debug_plan_id==DEBUG_PLAN_LEFT30_40) &&
                s_translation_mode==1U && !s_route_trial &&
                AppDebugPlan40Allowed(g_debug_plan_id,s_translation_mode,s_distance_max_rpm,s_distance_target_mm)) ?
                Chassis_Left40DriftCommands(s_translation_base_rpm,effective_heading,s_commands[2]) :
#endif
                (!s_route_trial && s_translation_mode==1U && APP_LEFT_TRIM_ACTIVE) ?
                Chassis_LeftTrimCommands(s_translation_base_rpm,effective_heading,s_commands[2]) :
                (s_route_trial ? Auto_RouteTranslationCommands(s_translation_mode,
                    s_translation_base_rpm,effective_heading,s_commands[2]) :
                 Chassis_TranslationProfileCommands(s_translation_mode,
                    s_translation_base_rpm,effective_heading,s_commands[2]))) :
#endif
            Chassis_TranslationHoldCommandsAtSpeed(s_translation_mode, s_translation_base_rpm, effective_heading, s_commands[2])
#if APP_DISTANCE_SCURVE_ACTIVE
            )
#endif
            : (s_turn_brake_trial ? Chassis_TurnBrakeCommands(effective_heading, s_commands[2]) :
                Chassis_HeadingCommands(effective_heading, s_commands[2]))) != 1U)
        {
            Auto_CutLocked(8U);
            taskEXIT_CRITICAL();
            return;
        }
        s_heading_applied_rpm = effective_heading;
        s_translation_applied_base = s_translation_base_rpm;
        s_heading_update_tick = now;
        g_chassis_auto_start_mask[2] = 0U;
        Auto_EnterLocked(CHASSIS_AUTO_START, now);
        state = CHASSIS_AUTO_START;
#if APP_BASELINE40_ACTIVE
        if(g_chassis_auto_tail_snapshots.valid_mask&1U) Auto_TailSnapshotRecordLocked(1U,now);
#endif
    }

    if ((state == CHASSIS_AUTO_START || state == CHASSIS_AUTO_RUN) && s_stop_due)
    { Auto_EnterLocked(CHASSIS_AUTO_STOP, now); state = CHASSIS_AUTO_STOP; }
    if ((state == CHASSIS_AUTO_DISABLE) || (state == CHASSIS_AUTO_ENABLE) ||
        (state == CHASSIS_AUTO_START))
    {
        if (s_monitor_between)
        { s_monitor_between = 0U; taskEXIT_CRITICAL(); Auto_Monitor(session); return; }
    }
    if ((state == CHASSIS_AUTO_VERIFY_OFF) || (state == CHASSIS_AUTO_VERIFY_ON))
    {
        expected = (state == CHASSIS_AUTO_VERIFY_ON) ? 1U : 0U;
        if (Auto_AllStatusSinceLocked(now) &&
            ((state == CHASSIS_AUTO_VERIFY_OFF) || Auto_AllSpeedSinceLocked(now)))
        {
            for (i = 0U; i < 4U; i++) if ((Auto_CheckedFlags(i) & 0x0DU) != expected) break;
            if (i != 4U) Auto_CutLocked(1U);
            else if ((state == CHASSIS_AUTO_VERIFY_ON) && !Auto_ZeroSpeedLocked())
                Auto_CutLocked(7U);
            else if (state == CHASSIS_AUTO_VERIFY_OFF) Auto_EnterLocked(CHASSIS_AUTO_ENABLE, now);
            else
            {
#if APP_POSITION_DIAGNOSTIC
                taskEXIT_CRITICAL();
                if (Auto_EndpointStep(session, 0U)) return;
                taskENTER_CRITICAL();
                now = xTaskGetTickCount(); Auto_CheckLocked(now);
                if (!g_chassis_auto_active || g_chassis_auto_session != session ||
                    g_chassis_auto_state != CHASSIS_AUTO_VERIFY_ON)
                { taskEXIT_CRITICAL(); return; }
#endif
#if APP_POSITION_DIAGNOSTIC
                if (s_distance_mode)
                {
                    if (s_endpoint_index >= s_endpoint_count || s_endpoints[s_endpoint_index].start_mask != 15U)
                    { Auto_CutDetailLocked(3U,7U,0U,0U); taskEXIT_CRITICAL(); return; }
                    for (i = 0U; i < 4U; i++)
                    {
                        s_distance_seen_ms[i] = s_endpoints[s_endpoint_index].start_ms[i];
                        s_distance_seen_raw[i] = s_endpoints[s_endpoint_index].start_raw[i];
                        s_distance_seen_sign[i] = s_endpoints[s_endpoint_index].start_sign[i];
                        s_position.sign[i] = s_distance_seen_sign[i];
                        s_position.raw[i] = s_distance_seen_raw[i]; s_position.result[i] = 1U;
                        s_position_tick[i] = (TickType_t)(s_distance_seen_ms[i] / portTICK_PERIOD_MS);
                    }
                    s_position_valid = 15U; s_position.sequence += 4U;
                }
#endif
                s_run_started = s_stop_due = 0U;
                Auto_EnterLocked(CHASSIS_AUTO_START, now);
            }
            taskEXIT_CRITICAL(); return;
        }
        taskEXIT_CRITICAL(); Auto_Monitor(session); return;
    }
    if (state == CHASSIS_AUTO_SETTLE)
    {
        if (Auto_AllSpeedSinceLocked(now) && Auto_ZeroSpeedLocked() &&
            ((TickType_t)(now - s_phase_tick) >= pdMS_TO_TICKS(CHASSIS_AUTO_GAP_MS)))
        {
            if ((s_finish_requested != 0U) || (g_chassis_auto_segment == 2U))
            {
#if APP_POSITION_DIAGNOSTIC
                taskEXIT_CRITICAL();
                if (Auto_EndpointStep(session, 1U)) return;
                taskENTER_CRITICAL();
                now = xTaskGetTickCount(); Auto_CheckLocked(now);
                if (!g_chassis_auto_active || g_chassis_auto_session != session ||
                    g_chassis_auto_state != CHASSIS_AUTO_SETTLE)
                { taskEXIT_CRITICAL(); return; }
                if (s_endpoint_index < s_endpoint_count && s_heading_session)
                    s_endpoints[s_endpoint_index].outcome = 1U;
#endif
                g_chassis_auto_state = CHASSIS_AUTO_DONE;
                g_chassis_auto_result = 1U; g_chassis_auto_cause = 0U;
                g_chassis_auto_active = 0U;
                g_chassis_auto_cut_vm = AUTO_SEQUENCE_HOLD() ? 0U : 1U;
            }
            else
            {
                g_chassis_auto_segment++; s_run_started = s_stop_due = 0U;
                Auto_EnterLocked(CHASSIS_AUTO_START, now);
            }
            taskEXIT_CRITICAL(); return;
        }
        taskEXIT_CRITICAL(); Auto_Monitor(session); return;
    }
    if (state == CHASSIS_AUTO_RUN)
    { taskEXIT_CRITICAL(); Auto_Monitor(session); return; }
    index = s_motor_index;
    if (index >= 4U) { Auto_CutLocked(6U); taskEXIT_CRITICAL(); return; }
    if ((state == CHASSIS_AUTO_START) && !s_run_started)
    {
        s_run_tick = now;
#if APP_DISTANCE_SCURVE_ACTIVE
        s_profile_follow_tick = now;
#endif
        s_run_started = 1U;
        if (s_heading_session == 1U) s_heading_update_tick = now;
    }
    if (state == CHASSIS_AUTO_START) Auto_BatchSendLocked(index, xTaskGetTickCount());
    taskEXIT_CRITICAL();

    if (state == CHASSIS_AUTO_DISABLE)
        result = CAN1_SetMotorEnable((uint8_t)(index + 1U), 0U, &reply);
    else if (state == CHASSIS_AUTO_ENABLE)
        result = CAN1_SetMotorEnable((uint8_t)(index + 1U), 1U, &reply);
    else if (state == CHASSIS_AUTO_START)
    {
        ChassisMotorCommand command = s_commands[g_chassis_auto_segment][index];
        result = (s_mode == 1U) ? 1U : CAN1_SetEmmSpeedRaw(command.address,
            command.direction, command.speed_raw, ZDT_EMM_MOTION_ACCELERATION, &reply); /* Emm加速度档位，外层轨迹保持。 */
    }
    else if (state == CHASSIS_AUTO_STOP)
        result = (s_mode == 1U) ? 1U : CAN1_StopMotor((uint8_t)(index + 1U), &reply);
    else return;

    taskENTER_CRITICAL();
    if ((session == g_chassis_auto_session) && g_chassis_auto_active &&
        (g_chassis_auto_state == state))
    {
        g_chassis_auto_last_address = index + 1U; g_chassis_auto_io_result = result;
        /* A late successful STOP acknowledgement is still a real acknowledgement. */
        if (state == CHASSIS_AUTO_START)
            Auto_BatchReplyLocked(session, index, result, xTaskGetTickCount());
        if (result != 1U)
            Auto_CutLocked((state == CHASSIS_AUTO_START) ? 4U :
                           ((state == CHASSIS_AUTO_STOP) ? 5U : 1U));
        else
        {
            if (state == CHASSIS_AUTO_START) {
                ChassisMotorCommand command=s_commands[g_chassis_auto_segment][index];
                int32_t target=command.direction ? -(int32_t)command.speed_raw : (int32_t)command.speed_raw;
                DirectionGuard_Ack(&s_direction_guard[index],target,(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS);
                g_chassis_auto_start_mask[g_chassis_auto_segment] |= 1UL << index;
            }
            if (state == CHASSIS_AUTO_STOP) {
                DirectionGuard_Ack(&s_direction_guard[index],0,(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS);
                g_chassis_auto_stop_mask[g_chassis_auto_segment] |= 1UL << index;
            }
            s_motor_index++;
            if (s_motor_index == 4U)
            {
#if APP_POSITION_DIAGNOSTIC
                if(s_route_trial && s_translation_mode==1U && APP_LEFT_TRIM_ACTIVE &&
                    (state==CHASSIS_AUTO_START || state==CHASSIS_AUTO_STOP))
                {
                    Auto_LeftTrimAdvance((uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS);
                    s_left_trim_rpm=state==CHASSIS_AUTO_STOP ? 0U :
                        (uint32_t)((float)s_translation_applied_base*APP_LEFT_BACKWARD_RATIO+0.5f);
                }
#endif
                if (state == CHASSIS_AUTO_DISABLE) Auto_EnterLocked(CHASSIS_AUTO_VERIFY_OFF, xTaskGetTickCount());
                else if (state == CHASSIS_AUTO_ENABLE) Auto_EnterLocked(CHASSIS_AUTO_VERIFY_ON, xTaskGetTickCount());
                else if (state == CHASSIS_AUTO_START) Auto_EnterLocked(CHASSIS_AUTO_RUN, xTaskGetTickCount());
                else Auto_EnterLocked(CHASSIS_AUTO_SETTLE, xTaskGetTickCount());
            }
            else if (state != CHASSIS_AUTO_STOP) s_monitor_between = 1U;
        }
    }
    taskEXIT_CRITICAL();
}

/* 此处仅交接数据，不发CAN、不修改VM或原自动测试状态。 */


uint32_t ChassisAuto_HeadingPublish(float command_rpm, uint32_t stop_required)
{
    int32_t limit = s_turn_brake_trial ? (int32_t)APP_TURN_BRAKE_MAX_RPM : 5;
    uint32_t valid = ((command_rpm >= -limit) && (command_rpm <= limit) &&
        (stop_required <= 1U) &&
        ((stop_required == 0U) || (command_rpm == 0))) ? 1U : 0U;

    taskENTER_CRITICAL();
    /* 非法发布也覆盖旧指令，不能继续使用上一次非零轮速。 */
    s_heading_request.command_rpm = valid ? command_rpm : 0;
    s_heading_request.stop_required = valid ? stop_required : 1U;
    s_heading_request.sequence++;
    s_heading_request_tick = xTaskGetTickCount();
    s_heading_request_valid = valid;
    taskEXIT_CRITICAL();
    return valid;
}

uint32_t ChassisAuto_HeadingRead(ChassisHeadingRequest *request)
{
    uint32_t valid;
    TickType_t now;
    if (request == NULL) return 0U;

    taskENTER_CRITICAL();
    now = xTaskGetTickCount();
    valid = s_heading_request_valid;
    if ((valid != 0U) &&
        ((TickType_t)(now - s_heading_request_tick) >=
         pdMS_TO_TICKS(CHASSIS_HEADING_MAILBOX_MAX_AGE_MS)))
    {
        s_heading_request_valid = 0U;
        valid = 0U;
    }
    *request = s_heading_request;
    if (valid == 0U)
    {
        request->command_rpm = 0;
        request->stop_required = 1U;
    }
    taskEXIT_CRITICAL();
    return valid;
}

/* 请求有序结束本次序列：只置标志，由唯一CAN任务逐台停车。 */
uint32_t ChassisAuto_RequestStop(void)
{
    uint32_t accepted = 0U;
    taskENTER_CRITICAL();
    if ((g_chassis_auto_active == 1U) &&
        (g_chassis_auto_cut_vm == 0U) &&
        (g_chassis_auto_state >= CHASSIS_AUTO_START) &&
        (g_chassis_auto_state <= CHASSIS_AUTO_SETTLE))
    {
        /* 重复请求不能延长第一次请求的停车截止。 */
        if (s_finish_requested == 0U)
        {
            s_finish_requested = 1U;
            
        }
#if APP_ZONE2_NAV_ENABLE
        if(s_nav.report.run_id && s_nav.report.session==g_chassis_auto_session)
            s_nav.requested_stop=1U;
#endif
        s_stop_due = 1U;
        accepted = 1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}
/* 单次旋转入口：只选旋转段，沿用原四轮准备和停车保护。 */
#if APP_ZONE2_NAV_ENABLE
extern volatile uint32_t g_vm_test_request;

static uint32_t Auto_NavNow(void)
{ return (uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS; }

static uint32_t Auto_NavNewer(uint32_t t,uint32_t older)
{ return (int32_t)(t-older)>0; }

static uint32_t Auto_NavFeedbackReady(uint32_t now)
{
    uint32_t i, wheel_age=s_nav.wheel_retry ? ZONE2_WHEEL_RETRY_AGE_MS : ZONE2_WHEEL_AGE_MS;
    if (s_nav.report.position_mask!=ZONE2_FULL_MASK || s_nav.report.status_mask!=ZONE2_FULL_MASK)
        return 0U;
    for (i=0U;i<4U;i++) {
        uint32_t missed=s_nav.report.status_miss_streak[i];
        uint32_t status_limit=missed==1U ? ZONE2_STATUS_ONE_MISS_MS : ZONE2_STATUS_AGE_MS;
        if (now-s_nav.report.wheel_ms[i]>wheel_age ||
            missed>1U || now-s_nav.report.status_ms[i]>status_limit ||
            Auto_NavProtection(i)) return 0U;
    }
    return 1U;
}

static uint32_t Auto_NavQuiet(uint32_t now,uint32_t anchor,uint32_t dwell)
{
    uint32_t i;
    if (s_nav.quiet_seen!=ZONE2_FULL_MASK || s_nav.report.position_mask!=ZONE2_FULL_MASK)
        return 0U;
    for (i=0U;i<4U;i++)
        if (!Auto_NavNewer(s_nav.quiet_ms[i],anchor) ||
            s_nav.report.wheel_ms[i]-s_nav.quiet_ms[i]<dwell ||
            now-s_nav.report.wheel_ms[i]>ZONE2_WHEEL_AGE_MS ||
            s_nav.report.wheel_decirpm[i]!=0) return 0U;
    return 1U;
}

static uint32_t Auto_NavStopQuiet(uint32_t now)
{
    return !s_nav.stop_failure && g_chassis_auto_stop_mask[g_chassis_auto_segment]==ZONE2_FULL_MASK &&
        Auto_NavQuiet(now,s_nav.report.stop_ack_ms,ZONE2_STOP_QUIET_MS);
}

static void Auto_NavFaultLocked(uint32_t cause,uint32_t io,uint32_t address,TickType_t now)
{
    if (!s_nav.stop_failure) {
        s_nav.stop_failure=cause;
        s_nav.stop_failure_io=io;
        s_nav.stop_failure_address=address;
    }
    /* STOP intent retained without a total-duration timer. */
    s_finish_requested=s_stop_due=1U;
}

#if APP_SPEED_TRIAL160
/* Admit integer-RPM trial commands only after each official 0x1A status check. */
uint32_t ChassisAuto_SpeedTrialPermit(uint8_t address,uint16_t rpm)
{
#if VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
    (void)address; (void)rpm;
    return 0U;
#else
    PowerCommandStatus power;
    Power_ReadCommandStatus(&power);
    return address>=1U && address<=4U && rpm<=APP_SPEED_TRIAL160_MAX_RPM &&
        s_nav.report.options_mask==ZONE2_FULL_MASK && s_nav.pending && s_vm_requested &&
        s_nav.report.run_id && s_nav.report.session==g_chassis_auto_session &&
        power.active && power.enable_count==s_nav.report.power_epoch &&
        g_chassis_auto_active && !s_stop_due && !g_chassis_auto_cut_vm &&
        !g_safety_fault && !g_rtos_fault && !g_can_ctrl_fault_latched &&
        (g_chassis_auto_state==CHASSIS_AUTO_START || g_chassis_auto_state==CHASSIS_AUTO_RUN) &&
        Auto_NavFeedbackReady(Auto_NavNow());
#endif
}

static void Auto_SpeedTrialProbe(uint32_t slot,uint32_t epoch)
{
    PowerCommandStatus power;
    uint32_t i=s_nav.report.options_address, reply_ms=0U, result;
    uint16_t flags=0U;
#if VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
    if (i>=4U) return;
#else
    if (i>=4U || s_nav.report.options_result) return;
#endif
    result=CAN1_ReadWheelOptionsBounded((uint8_t)(i+1U),slot,&flags,&reply_ms);
    taskENTER_CRITICAL();
    Power_ReadCommandStatus(&power);
    if (!g_chassis_auto_active && power.active && power.enable_count==epoch &&
        s_vm_requested && g_vm_test_request && !g_chassis_auto_cut_vm) {
        s_nav.report.options_flags[i]=flags;
        s_nav.report.options_ms[i]=reply_ms;
#if VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
        s_nav.report.options_address=(i+1U)%4U;
        s_nav.report.options_mask&=~(1UL<<i);
        if (result==1U && (flags&0x0086U)==0x0006U)
            s_nav.report.options_mask|=1UL<<i;
        s_nav.report.options_result=result==1U ? 0U : result;
#else
        /* 0x1A is the documented 16-bit driver-options status word. */
        if (result==1U && (flags&0x0086U)==0x0006U) {
            s_nav.report.options_mask|=1UL<<i;
            s_nav.report.options_address=i+1U;
        } else {
            s_nav.report.options_result=result==1U ? 9U : result;
        }
#endif
    }
    taskEXIT_CRITICAL();
}
#endif

uint32_t ChassisAuto_Zone2Prime(uint32_t run_id)
{
    uint32_t accepted=0U;
    if (!run_id) return 0U;
    taskENTER_CRITICAL();
    if (run_id==s_nav.report.run_id && g_vm_test_request && !g_chassis_auto_cut_vm)
        accepted=1U;
    else if (!s_nav.report.run_id && g_chassis_auto_state==CHASSIS_AUTO_IDLE &&
        !g_vm_test_request && g_safety_ready && !g_rtos_fault && !g_safety_fault &&
        !g_can_ctrl_fault_latched && CAN1_EmmSettingsConfirmed() && ChassisAuto_BeginSequence()) {
        s_nav.report.run_id=run_id;
        g_vm_test_request=1U;
        accepted=1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

uint32_t ChassisAuto_Zone2Disarm(void)
{
    uint32_t idle;
    taskENTER_CRITICAL();
    idle=!g_chassis_auto_active;
    if (idle) g_vm_test_request=0U;
    else if (!ChassisAuto_RequestStop()) Auto_CutLocked(9U);
    taskEXIT_CRITICAL();
    return idle;
}

static uint32_t Auto_Zone2Begin(uint32_t run_id,uint32_t expected_session,uint32_t station_departure)
{
    uint32_t accepted=0U,continued_after_stop=0U;
    PowerCommandStatus power;
    taskENTER_CRITICAL();
#if APP_TEST_MODE == 3U
    continued_after_stop=s_sequence_continue;
#endif
    Power_ReadCommandStatus(&power);
    if ((!station_departure || continued_after_stop) &&
        run_id && run_id==s_nav.report.run_id && expected_session==g_chassis_auto_session &&
        power.active && s_nav.report.power_epoch==power.enable_count &&
#if APP_SPEED_TRIAL160
        s_nav.report.options_mask==ZONE2_FULL_MASK &&
#endif
        Auto_NavFeedbackReady(Auto_NavNow()) && CAN1_EmmSettingsConfirmed() &&
        Auto_BeginPreparedBasicLocked(0U,NULL)) {
        s_nav.direct_start=station_departure;
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_LOCAL_ASTAR && !APP_MOTOR_OFFLINE_ONLY
        if(!s_nav.report.session && !continued_after_stop) s_nav.direct_start=1U;
#endif
        s_nav.report.session=g_chassis_auto_session;
        s_nav.continued_after_stop=continued_after_stop;
#if defined(ZONE2_CONFIRM_STALL)
        s_nav.stall_confirmed=0U;
#endif
        g_chassis_auto_segment=2U;
        s_nav.report.ack_generation=s_nav.report.attempt_generation=0U;
        s_nav.report.possible_mask=s_nav.report.ack_mask=s_nav.report.tx_complete_mask=0U;
        s_nav.report.stop_ack_ms=s_nav.report.zero_ack_ms=0U;
        s_nav.pending=s_nav.stop_failure=s_nav.quiet_seen=s_nav.committed_zero=s_nav.requested_stop=0U;
        accepted=1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

uint32_t ChassisAuto_Zone2Begin(uint32_t run_id,uint32_t expected_session)
{
    return Auto_Zone2Begin(run_id,expected_session,0U);
}

uint32_t ChassisAuto_Zone2BeginStationDeparture(uint32_t run_id,uint32_t expected_session)
{
    return Auto_Zone2Begin(run_id,expected_session,1U);
}

/* The final zero batch is already accepted and all four wheels are quiet. */
uint32_t ChassisAuto_Zone2ReleaseZero(uint32_t run_id,uint32_t session,uint32_t generation)
{
    uint32_t accepted=0U,now;
    PowerCommandStatus power;
    taskENTER_CRITICAL();
    now=Auto_NavNow();
    Power_ReadCommandStatus(&power);
    if(run_id && run_id==s_nav.report.run_id && session==s_nav.report.session &&
       session==g_chassis_auto_session && generation && generation==s_nav.report.ack_generation &&
       s_nav.report.ack_mask==ZONE2_FULL_MASK && s_nav.report.tx_complete_mask==ZONE2_FULL_MASK &&
       g_chassis_auto_state==CHASSIS_AUTO_RUN && g_chassis_auto_active &&
       s_sequence_hold && g_vm_test_request && s_vm_requested && s_used && power.active &&
       power.enable_count==s_nav.report.power_epoch && !g_chassis_auto_cut_vm &&
       !s_stop_due && !s_finish_requested && !s_nav.pending && !s_nav.stop_failure &&
       !g_chassis_auto_cause && !g_can_ctrl_fault_latched && Auto_BaseHealthy() &&
       s_nav.committed_zero && Auto_NavFeedbackReady(now) &&
       Auto_NavQuiet(now,s_nav.report.zero_ack_ms,1U)){
        g_chassis_auto_active=0U;
        s_sequence_continue=1U;
        s_used=0U;
        g_chassis_auto_result=0U;
        g_chassis_auto_state=CHASSIS_AUTO_IDLE;
        accepted=1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

uint32_t ChassisAuto_Zone2ReleaseCompleted(uint32_t run_id,uint32_t session)
{
    uint32_t accepted=0U;
    PowerCommandStatus power;
    taskENTER_CRITICAL();
    Power_ReadCommandStatus(&power);
    if (run_id && run_id==s_nav.report.run_id && session==s_nav.report.session &&
        g_vm_test_request && power.active && power.enable_count==s_nav.report.power_epoch &&
        !s_nav.stop_failure && Auto_NavFeedbackReady(Auto_NavNow()) &&
        Auto_NavStopQuiet(Auto_NavNow()))
        accepted=ChassisAuto_ReleaseCompleted(session);
    taskEXIT_CRITICAL();
    return accepted;
}

volatile int32_t v9_cmd[4];
static uint32_t Auto_NavSubmit(uint32_t run_id,uint32_t session,uint32_t generation,
    uint32_t batch_ms,uint32_t exact_time,const ChassisMotorCommand commands[4])
{
    uint32_t i,delay,zero=1U,accepted=0U;
    PowerCommandStatus power;
    if (!commands || !generation) return 0U;
    for (i=0U;i<4U;i++) {
#if APP_SPEED_TRIAL160
        const uint32_t raw_limit=APP_SPEED_TRIAL160_MAX_RPM*ZDT_EMM_RPM_TO_RAW;
#else
        const uint32_t raw_limit=(uint32_t)(g_fusion_motion_limits.wheel_rpm*(float)ZDT_EMM_RPM_TO_RAW);
#endif
        if (commands[i].address!=i+1U || commands[i].direction>1U ||
            commands[i].speed_raw>raw_limit) return 0U;
        if (commands[i].speed_raw) zero=0U;
    }
    taskENTER_CRITICAL();
    Power_ReadCommandStatus(&power);
    if (!exact_time) batch_ms=s_nav.report.next_batch_ms;
    delay=batch_ms-Auto_NavNow();
    if (run_id && run_id==s_nav.report.run_id && session==s_nav.report.session &&
        session==g_chassis_auto_session && g_chassis_auto_active && !s_stop_due &&
        (!exact_time || (batch_ms==s_nav.report.next_batch_ms && delay>0U && delay<=8U*ZONE2_SLOT_MS)) &&
        power.active && power.enable_count==s_nav.report.power_epoch && !s_nav.pending &&
        (g_chassis_auto_state==CHASSIS_AUTO_START || g_chassis_auto_state==CHASSIS_AUTO_RUN) &&
        generation==s_nav.report.ack_generation+1U &&
        (s_nav.report.ack_generation || zero || s_nav.direct_start)) {
        for (i=0U;i<4U;i++){
            s_nav.commands[i]=commands[i];
            v9_cmd[i]=(commands[i].direction==g_chassis_forward_direction[i]?1:-1)*(int32_t)commands[i].speed_raw;
        }
        s_nav.report.attempt_generation=generation;
#if APP_SPEED_TRIAL160
        s_nav.report.attempt_mask=0U;
#endif
        s_nav.report.possible_mask=s_nav.report.ack_mask=s_nav.report.tx_complete_mask=0U;
        for (i=0U;i<4U;i++) s_nav.report.tx_ms[i]=s_nav.report.reply_ms[i]=0U;
        s_nav.pending=1U;
        s_nav.batch_due_ms=batch_ms;
        s_nav.next_phase=0U;
        accepted=1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

uint32_t ChassisAuto_Zone2Submit(uint32_t run_id,uint32_t session,uint32_t generation,
    const ChassisMotorCommand commands[4])
{
    return Auto_NavSubmit(run_id,session,generation,0U,0U,commands);
}

uint32_t ChassisAuto_Zone2SubmitAt(uint32_t run_id,uint32_t session,uint32_t generation,
    uint32_t batch_ms,const ChassisMotorCommand commands[4])
{
    return Auto_NavSubmit(run_id,session,generation,batch_ms,1U,commands);
}

void ChassisAuto_Zone2Read(ChassisZone2CanStatus *snapshot)
{
    uint32_t now;
    PowerCommandStatus power;
    if (!snapshot) return;
    taskENTER_CRITICAL();
    now=Auto_NavNow();
    Power_ReadCommandStatus(&power);
    *snapshot=s_nav.report;
    snapshot->state=g_chassis_auto_state;
    snapshot->result=g_chassis_auto_result;
    snapshot->cause=s_nav.stop_failure ? s_nav.stop_failure : g_chassis_auto_cause;
    if (!power.active || power.enable_count!=s_nav.report.power_epoch || !s_vm_requested)
        snapshot->position_mask=snapshot->status_mask=0U;
    else {
        snapshot->feedback_ready=Auto_NavFeedbackReady(now);
        snapshot->ready=g_chassis_auto_active && !s_stop_due && !s_nav.pending &&
            (snapshot->state==CHASSIS_AUTO_START || snapshot->state==CHASSIS_AUTO_RUN);
        snapshot->zero_confirmed=s_nav.committed_zero && !s_stop_due &&
            Auto_NavQuiet(now,s_nav.report.zero_ack_ms,1U);
        snapshot->wheel_quiet=(snapshot->state==CHASSIS_AUTO_SETTLE || snapshot->state==CHASSIS_AUTO_DONE) &&
            Auto_NavStopQuiet(now);
    }
    taskEXIT_CRITICAL();
}

/* Each wheel keeps its first quiet sample as the anchor until a gap or drift restarts the dwell. */
static void Auto_NavRememberWheel(uint32_t i,const CAN1_EmmSystemFeedback *f)
{
    uint32_t bit=1UL<<i;
    uint32_t stopping=(g_chassis_auto_state==CHASSIS_AUTO_SETTLE ||
        g_chassis_auto_state==CHASSIS_AUTO_DONE);
    uint32_t anchor=stopping ? s_nav.report.stop_ack_ms : s_nav.report.zero_ack_ms;
    if ((stopping || s_nav.committed_zero) && Auto_NavNewer(f->request_ms,anchor) && !f->speed_decirpm) {
        uint32_t count=f->position_counts, fixed=s_nav.quiet_count[i];
        uint32_t span=count>=fixed ? count-fixed : fixed-count;
        uint32_t opposite=count && fixed && f->position_sign!=s_nav.quiet_sign[i];
#if APP_ZONE2_NAV_MOTION_ENABLE
        /* Use the same wheel tolerance before motion, at section joins and after STOP. */
        uint64_t signed_span=opposite ? (uint64_t)count+fixed : span;
        uint32_t drift=signed_span>ZONE2_WHEEL_QUIET_COUNTS;
#else
        uint32_t drift=span>1U || opposite;
#endif
        if (!(s_nav.quiet_seen&bit) || f->reply_ms-s_nav.report.wheel_ms[i]>ZONE2_WHEEL_AGE_MS || drift) {
            s_nav.quiet_ms[i]=f->reply_ms;
            s_nav.quiet_count[i]=count;
            s_nav.quiet_sign[i]=f->position_sign;
        }
        s_nav.quiet_seen|=bit;
    } else s_nav.quiet_seen&=~bit;
    s_nav.report.wheel_ms[i]=f->reply_ms;
    s_nav.report.position_sign[i]=f->position_sign;
    s_nav.report.position_counts[i]=f->position_counts;
    s_nav.report.wheel_decirpm[i]=f->speed_decirpm;
    s_nav.report.position_mask|=bit;
    s_speed_valid|=bit;
    s_speed_tick[i]=f->reply_ms/portTICK_PERIOD_MS;
    g_chassis_auto_driver_rpm[i]=(float)f->speed_decirpm*0.1f;
    Auto_OdometrySample(i,1U,f->position_sign,f->position_counts,f->reply_ms);
}

static void Auto_NavMonitor(uint32_t slot,uint32_t phase,uint32_t session,uint32_t epoch)
{
    CanRxMsg reply={0};
    CAN1_EmmSystemFeedback feedback={0};
    PowerCommandStatus power;
    uint32_t is_status=phase==7U, result, at=0U, bit;
    uint32_t i=is_status ? s_nav.status_cursor : s_nav.feedback_cursor;
    if (is_status) result=CAN1_ReadStatusBounded((uint8_t)(i+1U),slot,&reply,&at);
    else result=CAN1_ReadEmmSystemFeedbackBounded((uint8_t)(i+1U),slot,&reply,&feedback);
    taskENTER_CRITICAL();
    Power_ReadCommandStatus(&power);
    if (session==g_chassis_auto_session && epoch==power.enable_count && power.active &&
        s_vm_requested && !g_chassis_auto_cut_vm) {
        bit=1UL<<i;
        if (result==1U && (Auto_NavNow()-slot>CAN1_NAV_COMPLETION_MS ||
            (is_status ? at : feedback.reply_ms)-slot>CAN1_NAV_COMPLETION_MS))
            result=CAN1_TIMING_WINDOW;
        if (result!=1U ||
#if defined(ZONE2_CONFIRM_STALL)
            (is_status && Auto_NavConfirmStall() && (s_status_valid&bit) &&
                (s_nav.report.status_mask&bit) &&
                !Auto_NavNewer(at,s_nav.report.status_ms[i])) ||
#endif
            (!is_status && (!feedback.valid || feedback.address!=i+1U ||
                feedback.request_ms-slot>CAN1_NAV_ADMISSION_MS ||
                (int32_t)(feedback.reply_ms-feedback.request_ms)<0 ||
                ((s_nav.report.position_mask&bit) && !Auto_NavNewer(feedback.reply_ms,s_nav.report.wheel_ms[i]))))) {
            /* Keep the last genuine observation. Its original timestamp
             * governs eligibility; rotate so one bad node cannot starve the others. */
            if (is_status) {
                AUTO_MISS_STALL(bit);
                s_nav.report.status_misses[i]++;
                if (s_nav.report.status_miss_streak[i]<2U) s_nav.report.status_miss_streak[i]++;
                s_nav.status_cursor=(i+1U)%4U;
            } else {
                s_nav.report.wheel_misses[i]++;
                /* Retry at the next regular wheel slot once per full round of fresh replies. */
                s_nav.wheel_retry=s_nav.wheel_renewed_mask==ZONE2_FULL_MASK &&
                    g_chassis_auto_active && !s_stop_due &&
                    (g_chassis_auto_state==CHASSIS_AUTO_START || g_chassis_auto_state==CHASSIS_AUTO_RUN) &&
                    Auto_NavFeedbackReady(Auto_NavNow());
                s_nav.wheel_renewed_mask=0U;
                if (!s_nav.wheel_retry) s_nav.feedback_cursor=(i+1U)%4U;
            }
        } else if (is_status) {
#if defined(ZONE2_CONFIRM_STALL)
            /* Only consecutive, fresh status replies from this wheel confirm a stall. */
            s_nav.stall_confirmed&=~bit;
            if (Auto_NavConfirmStall() && (s_status_valid&bit) &&
                (s_nav.report.status_mask&bit) &&
                (reply.Data[1]&s_status[i]&0x04U) &&
                at-s_nav.report.status_ms[i]<=ZONE2_STATUS_ONE_MISS_MS)
                s_nav.stall_confirmed|=bit;
#endif
            s_nav.status_cursor=(i+1U)%4U;
            s_nav.report.status_miss_streak[i]=0U;
            s_nav.report.status_mask|=bit;
            s_nav.report.status_ms[i]=at;
            Auto_RecordStall(i,reply.Data[1],at/portTICK_PERIOD_MS);
            s_status_valid|=bit;
            s_status[i]=reply.Data[1];
            s_status_tick[i]=at/portTICK_PERIOD_MS;
            g_can_poll_result[i]=1U; g_can_poll_flags[i]=reply.Data[1];
            g_can_poll_tick[i]=s_status_tick[i]; g_can_poll_count[i]++;
            if (g_chassis_auto_active && Auto_NavProtection(i)) {
#if defined(ZONE2_CONFIRM_STALL)
                if (Auto_NavConfirmStall()) Auto_CutDetailLocked(2U,0U,result,i+1U);
                else
#endif
                Auto_CutLocked(2U);
            }
        } else {
            s_nav.feedback_cursor=(i+1U)%4U;
            s_nav.wheel_renewed_mask|=bit;
            if (s_nav.wheel_renewed_mask==ZONE2_FULL_MASK) s_nav.wheel_retry=0U;
            Auto_NavRememberWheel(i,&feedback);
#if !APP_SPEED_TRIAL160
            if (g_chassis_auto_active && g_chassis_auto_state<=CHASSIS_AUTO_RUN && !s_stop_due) {
                float limit=g_fusion_motion_limits.wheel_rpm*10.0f+5.0f;
                if ((float)feedback.speed_decirpm < -limit || (float)feedback.speed_decirpm > limit)
                    Auto_CutDetailLocked(8U,9U,result,i+1U);
            }
#endif
        }
    }
    taskEXIT_CRITICAL();
}

/* Enable only. Return 0 for ready, 1..4 for a fault, or wait for feedback. */
#define AUTO_VERIFY_WAIT 5U
static uint32_t Auto_NavVerifySpeedLocked(void)
{
    uint32_t i, result=0U;
    for (i=0U;i<4U;i++) {
        float rpm=g_chassis_auto_driver_rpm[i];
        if (rpm==0.0f) {
            s_verify_nonzero[i]=0U;
            continue;
        }
        if (!(rpm>=-1.0f && rpm<=1.0f)) return i+1U;
        /* Repeated scheduler visits to one CAN reply count only once. */
        if (!s_verify_nonzero[i] || s_verify_sample_tick[i]!=s_speed_tick[i]) {
            s_verify_sample_tick[i]=s_speed_tick[i];
            if (++s_verify_nonzero[i]>=3U) return i+1U;
        }
        result=AUTO_VERIFY_WAIT;
    }
    return result;
}

static void Auto_NavCutOnWheelVerifyLocked(uint32_t check,uint32_t address,uint32_t io)
{
#if APP_ZONE2_MISSION_ENABLE && !APP_ZONE2_CHASSIS_ONLY && !APP_MOTOR_OFFLINE_ONLY
    WatchdogWheelVerify sample;
    uint32_t i;

    sample.tick_ms=(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS;
    sample.session=g_chassis_auto_session;
    sample.state=g_chassis_auto_state;
    sample.check=check;
    sample.address=address;
    sample.io_result=io;
    sample.status_mask=s_status_valid;
    sample.speed_mask=s_speed_valid;
    for(i=0U;i<4U;i++) {
        sample.status[i]=s_status[i];
        sample.rpm[i]=g_chassis_auto_driver_rpm[i];
    }
    Watchdog_RecordWheelVerify(&sample);
#else
    (void)check;
    (void)address;
    (void)io;
#endif
    Auto_CutLocked(1U);
}

/* Preparation can use the old enable/disable transaction and its pre-enable check.
 * No normal movement is in progress; a missed absolute slot is still discarded. */
static void Auto_NavPrepare(uint32_t state,uint32_t session,uint32_t epoch)
{
    CanRxMsg reply={0};
    PowerCommandStatus power;
    uint32_t i=s_motor_index,result;
    TickType_t now;
    if (i>=4U) return;
    result=CAN1_SetMotorEnable((uint8_t)(i+1U),state==CHASSIS_AUTO_ENABLE,&reply);
    taskENTER_CRITICAL();
    Power_ReadCommandStatus(&power);
    if (power.active && epoch==power.enable_count && session==g_chassis_auto_session &&
        g_chassis_auto_active && state==g_chassis_auto_state) {
        now=xTaskGetTickCount();
        g_chassis_auto_last_address=i+1U; g_chassis_auto_io_result=result;
        if (result!=1U) Auto_NavCutOnWheelVerifyLocked(WATCHDOG_WHEEL_VERIFY_COMMAND,i+1U,result);
        else if (++s_motor_index==4U)
            Auto_EnterLocked(state==CHASSIS_AUTO_ENABLE ? CHASSIS_AUTO_VERIFY_ON : CHASSIS_AUTO_VERIFY_OFF,now);
    }
    taskEXIT_CRITICAL();
}

static void Auto_NavSend(uint32_t slot,uint32_t index,uint32_t run,uint32_t session,uint32_t epoch)
{
    CanRxMsg reply={0};
    CAN1_EmmSpeedReceipt receipt={0};
    PowerCommandStatus power;
    ChassisMotorCommand command;
    uint32_t result, bit=1UL<<index, generation, i, zero=1U;
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
    uint32_t departure_ack=0U;
#endif
    taskENTER_CRITICAL();
    Power_ReadCommandStatus(&power);
    if (!g_chassis_auto_active || s_stop_due || !power.active || !s_vm_requested ||
        power.enable_count!=epoch || run!=s_nav.report.run_id || session!=g_chassis_auto_session) {
        taskEXIT_CRITICAL(); return;
    }
    if (!s_nav.pending) {
        if (s_run_started && index==0U) Auto_NavFaultLocked(6U,0U,0U,xTaskGetTickCount());
        taskEXIT_CRITICAL(); return;
    }
    if (index && !s_nav.next_phase && !s_run_started) { taskEXIT_CRITICAL(); return; }
    if (!s_nav.next_phase && index==0U) s_nav.batch_start_ms=slot;
    if (index!=s_nav.next_phase || slot-s_nav.batch_due_ms!=index*20U ||
        Auto_NavNow()-slot>CAN1_NAV_ADMISSION_MS) {
        Auto_NavFaultLocked(6U,0U,index+1U,xTaskGetTickCount());
        taskEXIT_CRITICAL(); return;
    }
    if (!Auto_NavFeedbackReady(Auto_NavNow())) {
        Auto_NavFaultLocked(3U,0U,index+1U,xTaskGetTickCount());
        taskEXIT_CRITICAL(); return;
    }
    if (!s_run_started) { s_run_started=1U; s_run_tick=xTaskGetTickCount(); }
    command=s_nav.commands[index]; generation=s_nav.report.attempt_generation;
#if APP_SPEED_TRIAL160
    s_nav.report.attempt_mask|=bit;
#endif
    if (command.speed_raw) { s_nav.committed_zero=0U; s_nav.quiet_seen=0U; }
    taskEXIT_CRITICAL();

    result=CAN1_SetEmmSpeedRawBounded(command.address,command.direction,command.speed_raw,
#if APP_SPEED_TRIAL160
        0U,slot,&reply,&receipt);
#else
        ZDT_EMM_MOTION_ACCELERATION,slot,&reply,&receipt);
#endif

    taskENTER_CRITICAL();
    Power_ReadCommandStatus(&power);
    if (run==s_nav.report.run_id && session==s_nav.report.session && generation==s_nav.report.attempt_generation) {
        if (receipt.mailbox_accepted) s_nav.report.possible_mask|=bit;
        if (receipt.tx_complete) s_nav.report.tx_complete_mask|=bit;
        s_nav.report.tx_ms[index]=receipt.tx_ms;
        s_nav.report.reply_ms[index]=receipt.reply_ms;
        g_chassis_auto_last_address=index+1U; g_chassis_auto_io_result=result;
        if (g_chassis_auto_active && !s_stop_due && g_chassis_auto_session==session &&
            s_vm_requested && power.active && power.enable_count==epoch) {
            if (result!=1U || !receipt.mailbox_accepted || !receipt.tx_complete || !receipt.ack_valid ||
                receipt.tx_ms-slot>CAN1_NAV_ADMISSION_MS || receipt.reply_ms-slot>CAN1_NAV_COMPLETION_MS) {
                Auto_NavFaultLocked(4U,result,index+1U,xTaskGetTickCount());
            } else {
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
                departure_ack=command.speed_raw!=0U;
#endif
                s_nav.report.ack_mask|=bit;
                s_nav.next_phase++;
                DirectionGuard_Ack(&s_direction_guard[index],
                    command.direction ? -(int32_t)command.speed_raw : (int32_t)command.speed_raw,receipt.reply_ms);
                if (s_nav.report.ack_mask==ZONE2_FULL_MASK) {
                    for (i=0U;i<4U;i++) if (s_nav.commands[i].speed_raw) zero=0U;
                    if (zero && !s_nav.committed_zero) {
                        s_nav.report.zero_ack_ms=receipt.reply_ms;
                        s_nav.quiet_seen=0U;
                    }
                    s_nav.committed_zero=zero;
                    s_nav.report.ack_generation=generation;
                    s_nav.pending=0U;
                    g_chassis_auto_start_mask[2]=ZONE2_FULL_MASK;
                    g_chassis_auto_state=CHASSIS_AUTO_RUN;
                }
            }
        }
    }
    taskEXIT_CRITICAL();
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
    if(departure_ack)RegionDispatch_SourceDepartureWheelAck(receipt.tx_ms,receipt.reply_ms);
#endif
}

void ChassisAuto_Zone2CanStep(uint32_t slot_ms,uint32_t phase)
{
    PowerCommandStatus power;
    uint32_t now_ms,state,session,i,epoch;
    TickType_t now;
    taskENTER_CRITICAL();
    Power_ReadCommandStatus(&power);
    now=xTaskGetTickCount(); now_ms=(uint32_t)now*portTICK_PERIOD_MS;
    s_nav.report.next_batch_ms=slot_ms+(8U-phase)*ZONE2_SLOT_MS;
    if (!s_nav.report.run_id || !s_vm_requested || !power.active || g_chassis_auto_cut_vm ||
        !g_safety_ready || g_safety_fault || g_rtos_fault) {
        s_nav.report.position_mask=s_nav.report.status_mask=0U;
        s_nav.wheel_renewed_mask=s_nav.wheel_retry=0U;
        s_odometry_samples.mask=0U;
        taskEXIT_CRITICAL(); return;
    }
    epoch=power.enable_count;
    if (s_nav.report.power_epoch!=epoch) {
        if (s_nav.report.power_epoch) { Auto_CutLocked(2U); taskEXIT_CRITICAL(); return; }
        s_nav.report.power_epoch=epoch;
        s_nav.report.position_mask=s_nav.report.status_mask=0U;
        s_nav.wheel_renewed_mask=s_nav.wheel_retry=0U;
        s_odometry_samples.mask=0U;
    }
    if (now-power.enable_tick<pdMS_TO_TICKS(APP_HEADING_POWER_SETTLE_MS)) {
        taskEXIT_CRITICAL(); return;
    }
    if (!s_nav.can_normal) {
        taskEXIT_CRITICAL();
        /* Loopback leaves CAN normal mode uninitialized. The first legacy
         * read establishes it while inactive and contributes no timed sample. */
        if (phase==7U && now_ms-slot_ms<=CAN1_NAV_ADMISSION_MS) {
            CanRxMsg reply={0};
            uint32_t opened=CAN1_ReadStatus(1U,&reply);
            taskENTER_CRITICAL();
            Power_ReadCommandStatus(&power);
            if (opened==1U && s_vm_requested && power.active && epoch==power.enable_count)
                s_nav.can_normal=1U;
            taskEXIT_CRITICAL();
        }
        return;
    }
    Auto_CheckLocked(now);
    if (g_chassis_auto_cut_vm) { taskEXIT_CRITICAL(); return; }
    state=g_chassis_auto_state;
    session=g_chassis_auto_session;
    if (g_can_ctrl_fault_latched) {
        if (g_chassis_auto_active && (state==CHASSIS_AUTO_START || state==CHASSIS_AUTO_RUN))
            Auto_NavFaultLocked(4U,g_chassis_auto_io_result,g_chassis_auto_last_address,now);
        else if (state!=CHASSIS_AUTO_STOP) {
            if (g_chassis_auto_active) Auto_CutLocked(2U);
            taskEXIT_CRITICAL(); return;
        }
    }
    if ((state==CHASSIS_AUTO_START || state==CHASSIS_AUTO_RUN) && s_stop_due) {
        if (!s_nav.requested_stop && !s_nav.committed_zero && !s_nav.stop_failure)
            Auto_NavFaultLocked(5U,0U,0U,now);
        s_nav.quiet_seen=0U;
        Auto_EnterLocked(CHASSIS_AUTO_STOP,now);
        state=CHASSIS_AUTO_STOP;
    }
    if (state==CHASSIS_AUTO_STOP) {
        taskEXIT_CRITICAL();
        ChassisAuto_CanStep();
        taskENTER_CRITICAL();
        if (g_chassis_auto_state==CHASSIS_AUTO_SETTLE && session==g_chassis_auto_session) {
            s_nav.report.stop_ack_ms=(uint32_t)s_phase_tick*portTICK_PERIOD_MS;
            s_nav.quiet_seen=0U;
            if (s_nav.stop_failure)
                Auto_CutDetailLocked(s_nav.stop_failure,6U,s_nav.stop_failure_io,s_nav.stop_failure_address);
        }
        taskEXIT_CRITICAL();
        return;
    }
    if (state==CHASSIS_AUTO_SETTLE) {
        if (s_nav.stop_failure)
            Auto_CutDetailLocked(s_nav.stop_failure,6U,s_nav.stop_failure_io,s_nav.stop_failure_address);
        else if (Auto_AllSpeedSinceLocked(now) && Auto_ZeroSpeedLocked() &&
            Auto_NavStopQuiet(now_ms)) {
            g_chassis_auto_state=CHASSIS_AUTO_DONE;
            g_chassis_auto_result=1U; g_chassis_auto_cause=0U;
            g_chassis_auto_active=0U;
            g_chassis_auto_cut_vm=AUTO_SEQUENCE_HOLD() ? 0U : 1U;
        }
    }
    if (state==CHASSIS_AUTO_VERIFY_OFF || state==CHASSIS_AUTO_VERIFY_ON) {
        uint32_t on=(state==CHASSIS_AUTO_VERIFY_ON);
        if (Auto_AllStatusSinceLocked(now) && (!on || Auto_AllSpeedSinceLocked(now))) {
            for (i=0U;i<4U;i++) if ((Auto_CheckedFlags(i)&0x0DU)!=on) break;
            if (i<4U)
                Auto_NavCutOnWheelVerifyLocked(WATCHDOG_WHEEL_VERIFY_STATUS,i+1U,0U);
            /* A continued session already passed STOP and encoder hold. */
            else if (on && !s_nav.continued_after_stop) {
                uint32_t wheel=Auto_NavVerifySpeedLocked();
                if (!wheel) Auto_EnterLocked(CHASSIS_AUTO_START,now);
                else if (wheel!=AUTO_VERIFY_WAIT)
                    Auto_NavCutOnWheelVerifyLocked(WATCHDOG_WHEEL_VERIFY_ZERO_SPEED,wheel,0U);
            } else Auto_EnterLocked(on ? CHASSIS_AUTO_START : CHASSIS_AUTO_ENABLE,now);
        }
    }
    if (g_chassis_auto_cut_vm) { taskEXIT_CRITICAL(); return; }
    taskEXIT_CRITICAL();
#if APP_SPEED_TRIAL160
#if VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY
    if (state==CHASSIS_AUTO_IDLE && !(phase&1U) &&
        now_ms-slot_ms<=CAN1_NAV_ADMISSION_MS) {
#else
    if (state==CHASSIS_AUTO_IDLE && !(phase&1U) &&
        now_ms-slot_ms<=CAN1_NAV_ADMISSION_MS && s_nav.report.options_mask!=ZONE2_FULL_MASK) {
#endif
        Auto_SpeedTrialProbe(slot_ms,epoch);
        return;
    }
#endif
    if (phase&1U) {
        if (now_ms-slot_ms<=CAN1_NAV_ADMISSION_MS) Auto_NavMonitor(slot_ms,phase,session,epoch);
    } else if (state==CHASSIS_AUTO_START || state==CHASSIS_AUTO_RUN) {
        Auto_NavSend(slot_ms,phase/2U,s_nav.report.run_id,session,epoch);
    } else if ((state==CHASSIS_AUTO_ENABLE || state==CHASSIS_AUTO_DISABLE) &&
        now_ms-slot_ms<=CAN1_NAV_ADMISSION_MS) Auto_NavPrepare(state,session,epoch);
}

void ChassisAuto_Zone2SafetyReport(void)
{
    TickType_t status_tick[4],speed_tick[4];
    uint32_t i,protect=0U,status,position,enabled,now=Auto_NavNow();
    taskENTER_CRITICAL();
    enabled=s_vm_requested && !g_chassis_auto_cut_vm;
    status=s_nav.report.status_mask; position=s_nav.report.position_mask;
    for (i=0U;i<4U;i++) {
        status_tick[i]=s_nav.report.status_ms[i]/portTICK_PERIOD_MS;
        speed_tick[i]=s_nav.report.wheel_ms[i]/portTICK_PERIOD_MS;
#if defined(ZONE2_CONFIRM_STALL)
        /* The arming check owns fresh replies after Begin reset s_status_valid. */
        if ((g_chassis_auto_state!=CHASSIS_AUTO_VERIFY_OFF &&
             g_chassis_auto_state!=CHASSIS_AUTO_VERIFY_ON) || (s_status_valid&(1UL<<i)))
#endif
        if (Auto_NavProtection(i)) protect|=1UL<<i;
        if (now-s_nav.report.status_ms[i]>CHASSIS_AUTO_FRESH_MS) status&=~(1UL<<i);
        if (now-s_nav.report.wheel_ms[i]>CHASSIS_AUTO_FRESH_MS) position&=~(1UL<<i);
    }
    taskEXIT_CRITICAL();
    Safety_CanReport(enabled,status,protect,status_tick);
    Safety_MotionFeedbackReport(enabled,position,position,speed_tick,speed_tick);
}
#endif
uint32_t ChassisAuto_PrepareHeading(uint32_t dry_run,float command_rpm,
    int32_t trial_sign,ChassisAutoPreparedHeading *p)
{
    uint32_t i;
    ChassisMotorCommand turn[CHASSIS_WHEEL_COUNT];
    if(!p)return 0U;
    p->valid=0U;
    if(dry_run>1U || (trial_sign ?
        (!APP_TURN_BRAKE_TRIAL_ACTIVE || command_rpm!=0 ||
         (trial_sign!=1 && trial_sign!=-1) || !Chassis_TurnBrakeCommands(command_rpm,turn)) :
        (command_rpm==0 || !Chassis_HeadingCommands(command_rpm,turn))))return 0U;
    if(!Auto_PrepareBasicCommands(p->commands))return 0U;
    for(i=0;i<CHASSIS_WHEEL_COUNT;i++)p->commands[2][i]=turn[i];
    p->dry_run=dry_run;p->command_rpm=command_rpm;p->trial_sign=trial_sign;
    p->valid=1U;return 1U;
}
uint32_t ChassisAuto_BeginPreparedHeading(const ChassisAutoPreparedHeading *p,
    uint32_t expected_session)
{
    uint32_t i,accepted=0U,magnitude;
    float logical;
    if(!p || p->valid!=1U || p->dry_run>1U ||
       (p->trial_sign ? (!APP_TURN_BRAKE_TRIAL_ACTIVE || p->command_rpm!=0 ||
        (p->trial_sign!=1 && p->trial_sign!=-1)) :
        (p->command_rpm==0 || !(p->command_rpm>=-5.0f && p->command_rpm<=5.0f))))return 0U;
    magnitude=(uint32_t)((p->command_rpm<0 ? -p->command_rpm : p->command_rpm)*10.0f+0.5f);
    /* Recheck the prepared rotation using integer comparisons only. */
    for(i=0;i<CHASSIS_WHEEL_COUNT;i++) {
        logical=(i==CHASSIS_LEFT_REAR || i==CHASSIS_LEFT_FRONT) ? -p->command_rpm : p->command_rpm;
        if(p->commands[2][i].address!=i+1U || p->commands[2][i].speed_raw!=magnitude ||
           p->commands[2][i].direction!=(g_chassis_forward_direction[i]^(logical<0 ? 1U : 0U)))return 0U;
    }
    taskENTER_CRITICAL();
    if(g_chassis_auto_session==expected_session && !g_chassis_auto_active)
        accepted=Auto_BeginPreparedBasicLocked(p->dry_run,&p->commands[0][0]);
    if(accepted) {
        g_chassis_auto_segment=2U;s_heading_session=1U;
        s_forward_hold=0U;s_route_trial=0U;
        s_distance_mode=s_distance_reached=s_distance_fault_reason=0U;s_translation_mode=0U;
        s_turn_brake_trial=p->trial_sign ? 1U : 0U;
        s_heading_initial_rpm=p->trial_sign ? p->trial_sign : p->command_rpm;
        s_heading_pending_rpm=s_heading_applied_rpm=p->command_rpm;
        s_heading_update_tick=xTaskGetTickCount();s_heading_command_tick=s_heading_update_tick;
    }
    taskEXIT_CRITICAL();return accepted;
}
static uint32_t Auto_BeginHeading(uint32_t dry_run,float command_rpm,int32_t trial_sign)
{
    ChassisAutoPreparedHeading p;uint32_t session;
    if(!ChassisAuto_PrepareHeading(dry_run,command_rpm,trial_sign,&p))return 0U;
    taskENTER_CRITICAL();session=g_chassis_auto_session;taskEXIT_CRITICAL();
    return ChassisAuto_BeginPreparedHeading(&p,session);
}
uint32_t ChassisAuto_BeginHeading(uint32_t dry_run, float command_rpm)
{ return Auto_BeginHeading(dry_run,command_rpm,0); }
uint32_t ChassisAuto_BeginTurnBrake(int32_t direction)
{ return Auto_BeginHeading(0U,0,direction); }
/* 仅提交下一组轮速；CAN任务在整组边界取用，不在这里发帧。 */
uint32_t ChassisAuto_UpdateHeading(float command_rpm)
{
    uint32_t accepted = 0U;
    taskENTER_CRITICAL();
    if ((s_heading_session == 1U) && (g_chassis_auto_active == 1U) &&
        (g_chassis_auto_cut_vm == 0U) && (s_finish_requested == 0U) &&
        (s_stop_due == 0U) &&
        (g_chassis_auto_state >= CHASSIS_AUTO_DISABLE) &&
        (g_chassis_auto_state <= CHASSIS_AUTO_RUN))
    {
        /* 当前会话禁止反向：后续完成零速反向互锁后再扩展。 */
        if (!(command_rpm >= -(float)((s_forward_hold==1U && s_route_trial)?APP_SPEED_TRIAL160_HEADING_MAX_RPM:(s_turn_brake_trial ? APP_TURN_BRAKE_MAX_RPM : 5U)) &&
              command_rpm <= (float)((s_forward_hold==1U && s_route_trial)?APP_SPEED_TRIAL160_HEADING_MAX_RPM:(s_turn_brake_trial ? APP_TURN_BRAKE_MAX_RPM : 5U))) ||
            ((s_forward_hold == 1U) && (s_route_trial ? (command_rpm < -(float)APP_SPEED_TRIAL160_HEADING_MAX_RPM || command_rpm > (float)APP_SPEED_TRIAL160_HEADING_MAX_RPM) : ((command_rpm < -2) || (command_rpm > 2)))) ||
            ((s_heading_initial_rpm > 0) && (command_rpm < 0)) ||
            ((s_heading_initial_rpm < 0) && (command_rpm > 0)))
            Auto_CutLocked(8U);
        else
        {
            if (command_rpm != s_heading_pending_rpm)
            {
#if APP_IS_DEBUG
                /* 邮箱同值时使用最近一次有效发布；直接API则记本次接受时刻。 */
                uint32_t from_mailbox = s_heading_request_valid &&
                    !s_heading_request.stop_required && s_heading_request.command_rpm == command_rpm &&
                    (TickType_t)(xTaskGetTickCount() - s_heading_request_tick) <
                        pdMS_TO_TICKS(CHASSIS_HEADING_MAILBOX_MAX_AGE_MS);
                Auto_BatchChangedLocked(from_mailbox ? s_heading_request_tick : xTaskGetTickCount(),
                    from_mailbox ? 1U : 2U);
#endif
            }
            s_heading_pending_rpm = command_rpm;
            s_heading_command_tick = xTaskGetTickCount();
            accepted = 1U;
        }
    }
    taskEXIT_CRITICAL();
    return accepted;
}
uint32_t ChassisAuto_ReadStatus(ChassisAutoStatus *status)
{
    if (status == 0) return 0U;
    taskENTER_CRITICAL();
    status->state = g_chassis_auto_state;
    status->active = g_chassis_auto_active;
    status->result = g_chassis_auto_result;
    status->cause = g_chassis_auto_cause;
    status->session = g_chassis_auto_session;
    status->segment = g_chassis_auto_segment;
    /* 目标航向使用旋转段2，禁止误取前进或横移的停止应答。 */
    status->rotation_stop_mask = g_chassis_auto_stop_mask[2];
    status->heading_mode = s_heading_session;
    status->forward_hold_mode = s_forward_hold;
    status->translation_mode = s_translation_mode;
    status->distance_mode = s_distance_mode;
    status->distance_fault_reason = s_distance_fault_reason;
    status->distance_reached = s_distance_reached;
    status->distance_base_rpm = s_translation_base_rpm;
    status->distance_target_mm = s_distance_target_mm;
    status->distance_progress_mm = s_distance_progress_mm;
    status->distance_profile_mode = status->distance_profile_done = 0U;
    status->distance_reference_mm = status->distance_reference_rpm = 0.0f;
#if APP_DISTANCE_SCURVE_ACTIVE
    status->distance_profile_mode = s_profile_active;
    if (s_profile_active)
    {
        status->distance_profile_done = s_profile_done;
        status->distance_reference_mm = s_distance_reference.position_mm;
        status->distance_reference_rpm = s_distance_reference.speed_mm_s/s_profile_mm_per_rpm_s;
    }
#endif
    status->dry_run = s_mode;
    status->cut_vm = g_chassis_auto_cut_vm;
    taskEXIT_CRITICAL();
    return 1U;
}

/* 只改原有执行器的命令向量；失能/使能/零速核验和停止保护共用。 */
/* 仅作局部数学计算，无CAN/VM副作用；调用者必须退出外层临界区。 */
#if APP_DISTANCE_SCURVE_ACTIVE
static float Auto_ControlTargetMm(uint32_t mode,uint32_t rpm,float mm,float route_speed)
{
#if APP_CONTROL_DISTANCE_RATIO_ENABLE
    if (route_speed==0.0f && mm==2100.0f &&
        AppDebugPlan40Allowed(g_debug_plan_id,mode,rpm,mm)) {
        if(mode==0U) return mm*APP_FORWARD_CONTROL_DISTANCE_RATIO;
        if(mode==1U && APP_LEFT40_DRIFT_TRIM_ENABLE) return mm*APP_LEFT_CONTROL_DISTANCE_RATIO;
        if(mode==2U && APP_RIGHT40_FORWARD_TRIM_ENABLE) return mm*APP_RIGHT_CONTROL_DISTANCE_RATIO;
        if(mode==3U) return mm*APP_BACKWARD_CONTROL_DISTANCE_RATIO;
    }
#else
    (void)mode;(void)rpm;(void)route_speed;
#endif
    return mm;
}
#endif
static uint32_t Auto_PrepareTranslationEx(uint32_t motion_mode, uint32_t base_rpm,
    uint32_t run_ms, float distance_mm,float route_speed,ChassisAutoPreparedTranslation *prepared)
{
    if (!prepared) return 0U;
    prepared->valid = 0U;prepared->route_reference_mm_s=0.0f;
    if(route_speed!=0.0f && !MotionRoute_ShapeAllowed(motion_mode,base_rpm,run_ms,distance_mm,route_speed)) return 0U;
    if (__get_BASEPRI() || __get_PRIMASK() || motion_mode > 3U ||
        base_rpm < 3U || (base_rpm > 15U && route_speed==0.0f && !MotionTrial20Allowed(motion_mode,base_rpm,distance_mm) && !MotionTrial40Allowed(motion_mode,base_rpm,distance_mm))) return 0U;
    if (distance_mm != 0.0f)
    {
#if APP_POSITION_DIAGNOSTIC
        if ((!route_speed && (!MotionDistanceAllowed(motion_mode,base_rpm,distance_mm) ||
                run_ms != MotionDistanceRunMsFor(motion_mode,base_rpm,distance_mm))) ||
            !Chassis_DistanceSelfTest()) return 0U;
#else
        return 0U;
#endif
    }
    else if (!run_ms || run_ms > 10000U) return 0U;
    if (!Auto_PrepareBasicCommands(prepared->commands)) return 0U;
#if APP_DISTANCE_SCURVE_ACTIVE
    if (distance_mm>0.0f)
    { if (!Chassis_TranslationProfileCommands(motion_mode,0U,0,prepared->commands[2])) return 0U; }
    else
#endif
    if (!Chassis_TranslationHoldCommandsAtSpeed(motion_mode,base_rpm,0,prepared->commands[2])) return 0U;
#if APP_DISTANCE_SCURVE_ACTIVE
    prepared->profile.valid = 0U;
    if (distance_mm > 0.0f)
    {
        MotionProfileLimits limits;
        float factor;
        if (!Chassis_CalibrateDistanceMm(motion_mode,
                3.14159265358979323846f*g_chassis_geometry.wheel_diameter_mm/60.0f,&factor)) return 0U;
        limits.speed = MotionDistanceReferenceSpeed(factor,base_rpm);
        limits.acceleration = MotionDistanceAcceleration(motion_mode,base_rpm,distance_mm) -
            factor*2.0f*MotionDistanceFollowRpm(base_rpm)*APP_DISTANCE_SCURVE_FOLLOW_OMEGA;
        limits.jerk = MotionDistanceJerk(motion_mode,base_rpm,distance_mm) -
            factor*6.0f*MotionDistanceFollowRpm(base_rpm)*
                APP_DISTANCE_SCURVE_FOLLOW_OMEGA*APP_DISTANCE_SCURVE_FOLLOW_OMEGA;
        if(route_speed!=0.0f) {
            uint32_t expected_rpm,expected_ms;
            if(!MotionRoute_Build(motion_mode,distance_mm,route_speed,&prepared->profile,&expected_rpm,&expected_ms) ||
                expected_rpm!=base_rpm || expected_ms!=run_ms) return 0U;
        } else if(!MotionProfile_Prepare(&prepared->profile,Auto_ControlTargetMm(motion_mode,base_rpm,distance_mm,route_speed),&limits)) return 0U;
        if (
            prepared->profile.duration_s*1000.0f + APP_DISTANCE_SCURVE_FINAL_WAIT_MS >= (float)run_ms ||
            !Chassis_TranslationProfileCommands(motion_mode,0U,0,prepared->commands[2])) return 0U;
    }
#endif
    prepared->motion_mode = motion_mode; prepared->base_rpm = base_rpm;
    prepared->run_ms = run_ms; prepared->distance_mm = distance_mm;
    prepared->route_reference_mm_s=route_speed;
    prepared->valid = 1U;
    return 1U;
}
uint32_t ChassisAuto_PrepareTranslation(uint32_t mode,uint32_t rpm,uint32_t run_ms,
    float mm,ChassisAutoPreparedTranslation *prepared)
{ return Auto_PrepareTranslationEx(mode,rpm,run_ms,mm,0.0f,prepared); }
uint32_t ChassisAuto_PrepareRouteTranslation(uint32_t mode,uint32_t rpm,uint32_t run_ms,
    float mm,float speed,ChassisAutoPreparedTranslation *prepared)
{
    if(!(speed>0.0f)) { if(prepared) prepared->valid=0U;return 0U; }
    return Auto_PrepareTranslationEx(mode,rpm,run_ms,mm,speed,prepared);
}
uint32_t ChassisAuto_BeginPreparedTranslation(const ChassisAutoPreparedTranslation *prepared,
    uint32_t expected_session)
{
    uint32_t accepted = 0U;
    if(prepared && prepared->route_reference_mm_s!=0.0f &&
        !MotionRoute_ShapeAllowed(prepared->motion_mode,prepared->base_rpm,prepared->run_ms,
            prepared->distance_mm,prepared->route_reference_mm_s)) return 0U;
    if (!prepared || prepared->valid != 1U || prepared->motion_mode > 3U ||
        prepared->base_rpm < 3U || (prepared->base_rpm > 15U && prepared->route_reference_mm_s==0.0f &&
            !MotionTrial20Allowed(prepared->motion_mode,prepared->base_rpm,prepared->distance_mm) &&
            !MotionTrial40Allowed(prepared->motion_mode,prepared->base_rpm,prepared->distance_mm))) return 0U;
    if (prepared->distance_mm != 0.0f)
    {
#if APP_POSITION_DIAGNOSTIC
        if (!prepared->route_reference_mm_s &&
            (!MotionDistanceAllowed(prepared->motion_mode,prepared->base_rpm,prepared->distance_mm) ||
             prepared->run_ms != MotionDistanceRunMsFor(prepared->motion_mode,prepared->base_rpm,prepared->distance_mm))) return 0U;
#else
        return 0U;
#endif
    }
    else if (!prepared->run_ms || prepared->run_ms > 10000U) return 0U;
#if APP_DISTANCE_SCURVE_ACTIVE
    if (prepared->distance_mm > 0.0f)
    {
        float factor;
        MotionProfileLimits route_limits;uint32_t route_rpm;
        if(prepared->route_reference_mm_s!=0.0f) {
            if(!MotionRoute_Limits(prepared->motion_mode,prepared->distance_mm,prepared->route_reference_mm_s,&route_limits,&route_rpm) ||
                prepared->base_rpm!=route_rpm || prepared->run_ms!=MotionRoute_Deadline(prepared->profile.duration_s) ||
                prepared->profile.limits.speed!=route_limits.speed ||
                prepared->profile.limits.acceleration!=route_limits.acceleration ||
                prepared->profile.limits.jerk!=route_limits.jerk) return 0U;
        }
        if (!Chassis_CalibrateDistanceMm(prepared->motion_mode,
                3.14159265358979323846f*g_chassis_geometry.wheel_diameter_mm/60.0f,&factor) ||
            (!prepared->route_reference_mm_s && (prepared->profile.limits.speed != MotionDistanceReferenceSpeed(factor,prepared->base_rpm) ||
            prepared->profile.limits.acceleration != MotionDistanceAcceleration(prepared->motion_mode,prepared->base_rpm,prepared->distance_mm) -
                factor*2.0f*MotionDistanceFollowRpm(prepared->base_rpm)*APP_DISTANCE_SCURVE_FOLLOW_OMEGA ||
            prepared->profile.limits.jerk != MotionDistanceJerk(prepared->motion_mode,prepared->base_rpm,prepared->distance_mm) -
                factor*6.0f*MotionDistanceFollowRpm(prepared->base_rpm)*
                    APP_DISTANCE_SCURVE_FOLLOW_OMEGA*APP_DISTANCE_SCURVE_FOLLOW_OMEGA)) ||
            prepared->profile.boundary_s[0] != 0.0f || prepared->profile.position[0] != 0.0f ||
            prepared->profile.speed[0] != 0.0f || prepared->profile.acceleration[0] != 0.0f)
            return 0U;
    }
    if (prepared->distance_mm > 0.0f &&
        (prepared->profile.valid != 1U || prepared->profile.distance_mm != Auto_ControlTargetMm(prepared->motion_mode,prepared->base_rpm,prepared->distance_mm,prepared->route_reference_mm_s) ||
         !(prepared->profile.duration_s > 0.0f) ||
         !(prepared->profile.duration_s*1000.0f + APP_DISTANCE_SCURVE_FINAL_WAIT_MS < (float)prepared->run_ms))) return 0U;
#endif
    taskENTER_CRITICAL();
    if (g_chassis_auto_session == expected_session && g_chassis_auto_state == CHASSIS_AUTO_IDLE &&
        !g_chassis_auto_active && !g_chassis_auto_cut_vm)
    {
#if APP_POSITION_DIAGNOSTIC
        if (prepared->distance_mm > 0.0f && s_endpoint_count >= CHASSIS_POSITION_ENDPOINT_CAPACITY)
        { taskEXIT_CRITICAL(); return 0U; }
#endif
        accepted = Auto_BeginPreparedBasicLocked(0U, &prepared->commands[0][0]);
        if (accepted)
        {
            g_chassis_auto_segment = 2U;
            s_heading_session = s_forward_hold = 1U;
            s_translation_mode = prepared->motion_mode;
            s_translation_base_rpm = s_translation_applied_base = prepared->base_rpm;
            s_translation_run_ms = prepared->run_ms;s_route_trial=prepared->route_reference_mm_s!=0.0f;
#if APP_BASELINE40_ACTIVE
            s_lateral_enabled=(g_debug_plan_id==DEBUG_PLAN_FORWARD210_40 || g_debug_plan_id==DEBUG_PLAN_FORWARD150_40 || g_debug_plan_id==DEBUG_PLAN_FORWARD30_40) && prepared->motion_mode==0U &&
                AppDebugPlan40Allowed(g_debug_plan_id,prepared->motion_mode,prepared->base_rpm,prepared->distance_mm) &&
                prepared->route_reference_mm_s==0.0f && prepared->profile.valid==1U &&
                prepared->run_ms==APP_BASELINE40_RUN_MS && (*AppMotion_Live()->action_count)==1U;
            s_lateral_begin_ms=(*AppMotion_Live()->begin_ms)*portTICK_PERIOD_MS;
            if(s_lateral_enabled) Auto_TailSnapshotsResetLocked();
#endif
            s_heading_initial_rpm = s_heading_pending_rpm = s_heading_applied_rpm = 0;
            s_heading_update_tick = s_heading_command_tick = xTaskGetTickCount();
#if APP_POSITION_DIAGNOSTIC
            if (s_endpoint_index < s_endpoint_count)
                s_endpoints[s_endpoint_index].translation_mode = prepared->motion_mode;
            if (prepared->distance_mm > 0.0f)
            {
                s_distance_mode = 1U;
                s_distance_max_rpm = prepared->base_rpm;
                s_distance_target_mm = prepared->distance_mm;
                s_distance_progress_mm = 0.0f;
                s_endpoints[s_endpoint_index].distance_mode = 1U;
#if APP_DISTANCE_SCURVE_ACTIVE
                s_distance_profile = prepared->profile;
                s_profile_active = 1U; s_profile_done = 0U;
                (void)Chassis_CalibrateDistanceMm(prepared->motion_mode,
                    3.14159265358979323846f*g_chassis_geometry.wheel_diameter_mm/60.0f,&s_profile_mm_per_rpm_s);
                s_distance_reference = (MotionProfileSample){0};
                s_profile_follow_rpm = s_profile_follow_rate = 0.0f; s_profile_follow_tick = 0U;
                s_translation_base_rpm = s_translation_applied_base = 0U;
                /* 初批必须是零速，避免错误准备向量绕过曲线起步。 */
                for (uint32_t wheel = 0U; wheel < CHASSIS_WHEEL_COUNT; wheel++)
                {
                    s_commands[2][wheel].address = (uint8_t)(wheel+1U);
                    s_commands[2][wheel].direction = g_chassis_forward_direction[wheel];
                    s_commands[2][wheel].speed_raw = 0U;
                }
#endif
            }
#endif
        }
    }
    taskEXIT_CRITICAL();
    return accepted;
}

static uint32_t Auto_BeginTranslation(uint32_t dry_run, uint32_t motion_mode,
    uint32_t base_rpm, uint32_t run_ms, uint32_t max_run_ms)
{
    ChassisMotorCommand commands[CHASSIS_WHEEL_COUNT] = {0};
    uint32_t i, accepted;
    if ((run_ms == 0U) || (run_ms > max_run_ms) ||
        !Chassis_TranslationHoldCommandsAtSpeed(motion_mode, base_rpm, 0, commands)) return 0U;
    taskENTER_CRITICAL();
    accepted = ChassisAuto_BeginHeading(dry_run, 1);
    if (accepted == 1U)
    {
        s_forward_hold = 1U;
        s_translation_mode = motion_mode;
#if APP_POSITION_DIAGNOSTIC
        if (s_endpoint_index < s_endpoint_count)
            s_endpoints[s_endpoint_index].translation_mode = motion_mode;
#endif
        s_translation_base_rpm = s_translation_applied_base = base_rpm;
        s_translation_run_ms = run_ms;
        s_heading_initial_rpm = 0;
        s_heading_pending_rpm = s_heading_applied_rpm = 0;
        for (i = 0U; i < CHASSIS_WHEEL_COUNT; i++) s_commands[2][i] = commands[i];
    }
    taskEXIT_CRITICAL();
    return accepted;
}

uint32_t ChassisAuto_BeginTranslationTimed(uint32_t dry_run, uint32_t motion_mode,
    uint32_t base_rpm, uint32_t run_ms)
{ return Auto_BeginTranslation(dry_run,motion_mode,base_rpm,run_ms,10000U); }
uint32_t ChassisAuto_BeginTranslationDistance(uint32_t motion_mode, uint32_t max_rpm, float target_mm)
{
#if APP_POSITION_DIAGNOSTIC
#if APP_DISTANCE_SCURVE_ACTIVE
    ChassisAutoPreparedTranslation prepared;
    uint32_t session;
    if (!ChassisAuto_PrepareTranslation(motion_mode,max_rpm,MotionDistanceRunMsFor(motion_mode,max_rpm,target_mm),target_mm,&prepared)) return 0U;
    taskENTER_CRITICAL(); session = g_chassis_auto_session; taskEXIT_CRITICAL();
    return ChassisAuto_BeginPreparedTranslation(&prepared,session);
#else
    uint32_t accepted;
    if (!MotionDistanceAllowed(motion_mode,max_rpm,target_mm) ||
        !Chassis_DistanceSelfTest()) return 0U;
    taskENTER_CRITICAL();
    if (s_endpoint_count >= CHASSIS_POSITION_ENDPOINT_CAPACITY)
    { taskEXIT_CRITICAL(); return 0U; }
    accepted = Auto_BeginTranslation(0U,motion_mode,max_rpm,MotionDistanceRunMs(target_mm),MotionDistanceRunMs(target_mm));
    if (accepted)
    {
        s_distance_mode = 1U; s_distance_reached = s_distance_fault_reason = 0U; s_distance_max_rpm = max_rpm;
        s_distance_target_mm = target_mm; s_distance_progress_mm = 0.0f;
        s_endpoints[s_endpoint_index].distance_mode = 1U;
    }
    taskEXIT_CRITICAL(); return accepted;
#endif
#else
    (void)motion_mode; (void)max_rpm; (void)target_mm; return 0U;
#endif
}

uint32_t ChassisAuto_BeginForwardDistance(uint32_t max_rpm, float target_mm)
{ return ChassisAuto_BeginTranslationDistance(0U,max_rpm,target_mm); }

uint32_t ChassisAuto_BeginTranslationHold(uint32_t dry_run, uint32_t motion_mode)
{
    return ChassisAuto_BeginTranslationTimed(dry_run, motion_mode,
        (motion_mode == 0U) ? APP_FORWARD_HOLD_BASE_RPM : APP_LATERAL_HOLD_BASE_RPM,
        (motion_mode == 0U) ? APP_FORWARD_HOLD_RUN_MS : APP_LATERAL_HOLD_RUN_MS);
}

uint32_t ChassisAuto_UpdateForwardHold(float correction_rpm)
{
    uint32_t accepted = 0U;
    taskENTER_CRITICAL();
    if (s_forward_hold == 1U) accepted = ChassisAuto_UpdateHeading(correction_rpm);
    taskEXIT_CRITICAL();
    return accepted;
}

uint32_t ChassisAuto_BeginForwardHold(uint32_t dry_run)
{
    return ChassisAuto_BeginTranslationHold(dry_run, 0U);
}

/* 纯复制观察快照，不查询CAN、不改状态/采样时间，也不清故障。 */
uint32_t ChassisAuto_ReadWheelLog(ChassisWheelLog *snapshot)
{
    uint32_t i;TickType_t now;
    if (!snapshot) return 0U;
    taskENTER_CRITICAL();now=xTaskGetTickCount();
    snapshot->tick_ms=(uint32_t)now*portTICK_PERIOD_MS;
    snapshot->session=g_chassis_auto_session;snapshot->active=g_chassis_auto_active;
    snapshot->state=g_chassis_auto_state;snapshot->dry_run=s_mode;
    snapshot->speed_valid_mask=snapshot->ack_valid_mask=0U;
    for(i=0U;i<4U;i++) {
        snapshot->acknowledged_decirpm[i]=s_direction_guard[i].target_deci;
        snapshot->measured_decirpm[i]=ZdtEmm_RpmDeci(g_chassis_auto_driver_rpm[i]);
        snapshot->ack_ms[i]=s_direction_guard[i].ack_ms;
        snapshot->sample_ms[i]=(uint32_t)s_speed_tick[i]*portTICK_PERIOD_MS;
        snapshot->age_ms[i]=(uint32_t)(now-s_speed_tick[i])*portTICK_PERIOD_MS;
        if (!s_mode && s_direction_guard[i].valid) snapshot->ack_valid_mask|=1UL<<i;
        if (!s_mode && g_chassis_auto_active && (s_speed_valid&(1UL<<i)) &&
            (TickType_t)(now-s_speed_tick[i])<pdMS_TO_TICKS(CHASSIS_AUTO_FRESH_MS))
            snapshot->speed_valid_mask|=1UL<<i;
    }
    taskEXIT_CRITICAL();return 1U;
}
