#include "../../CHASSIS/USER/source_prepare_math.h"
#include "dm_can2.h"
#include "dm_can2_startup_plan.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

volatile uint32_t g_dm_jog_request = 0U;
volatile uint32_t g_dm_jog_first_fault=0U;
volatile uint32_t g_dm_startup_go=0U;
volatile int32_t g_dm_startup_raw_mdeg=0,g_dm_startup_work_mdeg=0;
volatile uint32_t g_dm_integrated_owner=0U;
volatile uint32_t g_dm_source_smooth=0U,g_dm_source_go=0U;
volatile uint32_t g_dm_parallel_group_active=0U,g_dm_parallel_group_go=0U;
volatile uint32_t g_dm_stage2_sync=0U;
volatile uint32_t g_dm_initial_observe=0U;
volatile float g_dm_source_accel_deg_s2=90.0f;
static uint32_t s_source_smooth;
static float s_source_duration;

/* 只供人工看护空载调试；上电默认不允许点位运动。 */
volatile uint32_t g_dm_point_enable = 0U;
volatile float g_dm_posvel_speed_deg_s = DM_CAN2_POSVEL_SPEED_DEG_S;
volatile float g_dm_posvel_latched_speed_deg_s = 0.0F;
volatile uint32_t g_dm_mode_change_state = 0U;
volatile uint32_t g_dm_posvel_holding = 0U;
volatile uint32_t g_dm_carrier_yaw_arrival;
/* 常使能直改目标：成功次数与回退次数，仅供观测。 */
volatile uint32_t g_dm_fast_retarget_count = 0U;
volatile uint32_t g_dm_fast_retarget_refused = 0U;
static uint32_t s_queued_request = 0U;
extern uint32_t VehicleArm_Stage3EmptyHandoffActive(void);
extern uint32_t VehicleArm_Stage3CarryActive(void);
volatile uint32_t g_dm_stage3_carry_target_feedback;
extern uint32_t VehicleArm_Stage3EmptyTargetPosted(float goal);
extern uint32_t VehicleArm_Stage3GroupStopPending(void);
volatile uint32_t g_dm_stage3_empty_target_sent;
static uint32_t s_stage3_empty_target_pending;
static uint32_t s_mode_pending = 0U, s_mode_attempted = 0U;
static TickType_t s_mode_tick;
static float s_speed;
volatile float g_dm_pick_target_deg = 177.833679F;
/* 用户明确存在偏差：仅作粗调初值，后续可独立调整，不当最终放料标定。 */
volatile float g_dm_place_target_deg = 33.8401489F;
volatile float g_dm_point_latched_deg = 0.0F;
volatile uint32_t g_dm_jog_state = 0U;
volatile uint32_t g_dm_jog_result = 0U;
volatile uint32_t g_dm_jog_stop_result = 0U;
volatile uint32_t g_dm_jog_tx_count = 0U;
volatile uint32_t g_dm_jog_rx_count = 0U;
volatile uint32_t g_dm_jog_elapsed_ms = 0U;
volatile float g_dm_jog_start_deg = 0.0F;
volatile float g_dm_jog_target_deg = 0.0F;
volatile float g_dm_jog_current_deg = 0.0F;
volatile float g_dm_jog_reference_deg = 0.0F;
volatile float g_dm_jog_tracking_error_deg = 0.0F;

#define JOG_RAD_PER_DEG 0.01745329252F
#define JOG_DEG_PER_RAD 57.2957795F
static TickType_t s_started, s_step, s_move_started, s_last_service;
static uint32_t s_cycle, s_pending = 0U, s_tx_done = 0U;
static uint32_t s_enable_possible = 0U, s_settled = 0U, s_clean_done = 0U;
static uint32_t s_motion_feedback_sequence, s_last_settle_sequence;
static uint8_t s_mailbox = CAN_TxStatus_NoMailBox;
static int32_t s_sign = 1;
static uint32_t s_point_mode = 0U;
/* 常使能直改目标用的梯形参考轨迹，避免位置速度模式末端指数爬行。 */
static uint32_t s_fast_traj = 0U;
static float s_fast_dur = 0.0F;
/* 只接受源区准备的新目标排队、且已独立确认失能的正常过渡。 */
uint32_t DM_CAN2_SourceTransitionPending(void)
{
 return ((g_dm_source_smooth && !g_dm_source_go) || (g_dm_parallel_group_active && !g_dm_parallel_group_go)) && g_dm_integrated_owner &&
    (s_queued_request==4U || s_queued_request==5U) &&
    g_dm_jog_state==8U && g_dm_jog_result==2U && g_dm_jog_stop_result==1U && !s_enable_possible;
}

static float s_point_goal;
static float DM_CAN2_DisplayRelativeDeg(float raw_deg);
static float s_pmax, s_vmax, s_tmax, s_start, s_target, s_reference;
static DM_CAN2_Feedback s_feedback;

static float JogAbs(float value) { return value < 0.0F ? -value : value; }

uint32_t DM_CAN2_JogIsBusy(void)
{
    return (g_dm_jog_state >= 1U && g_dm_jog_state <= 6U) ? 1U : 0U;
}

static uint32_t JogSend(CanTxMsg *tx, TickType_t now)
{
    CanRxMsg discard;
    uint32_t i;
    for (i = 0U; i < 3U && CAN_MessagePending(CAN2, CAN_FIFO0); i++)
        CAN_Receive(CAN2, CAN_FIFO0, &discard);
    CAN_ClearFlag(CAN2, CAN_FLAG_FOV0);
    s_stage3_empty_target_pending=0U;
    s_mailbox = CAN_Transmit(CAN2, tx);
    if (s_mailbox > 2U) return 0U;
    s_pending = 1U;
    s_tx_done = 0U;
    s_step = now;
    g_dm_jog_tx_count++;
    return 1U;
}

static void JogStop(uint32_t reason, TickType_t now);

static uint32_t JogSendReference(CanTxMsg *tx,TickType_t now,float reference)
{
    if((VehicleArm_Stage3EmptyHandoffActive() || VehicleArm_Stage3CarryActive()) &&
       VehicleArm_Stage3GroupStopPending())
    {JogStop(2U,now);return 1U;}
    if(!JogSend(tx,now))return 0U;
    /* 预置、使能与保持当前位置均不算首回收环的真实旋转目标。 */
    if(VehicleArm_Stage3EmptyTargetPosted(s_point_goal) &&
       (g_dm_jog_state==4U || g_dm_jog_state==5U) &&
       reference==s_target)s_stage3_empty_target_pending=1U;
    return 1U;
}

static void JogStop(uint32_t reason, TickType_t now)
{
    CanTxMsg tx;
    if(reason>2U)g_dm_initial_observe=0U;
    if (s_pending && s_mailbox <= 2U) CAN_CancelTransmit(CAN2, s_mailbox);
    s_stage3_empty_target_pending=0U;
    s_pending = 0U;
    s_mode_pending = 0U;
    g_dm_posvel_holding = 0U;
    DM_CAN2_CancelRead();
    if(reason>2U && !g_dm_jog_first_fault)g_dm_jog_first_fault=reason;
    g_dm_jog_result = reason;
    if (!s_enable_possible && g_dm_can2_motor_state==0U)
    { g_dm_jog_state = 8U; return; }
    g_dm_jog_state = 6U;
    g_dm_jog_stop_result = 0U;
    s_step = now;
    if (!DM_CAN2_BuildSwitch(0xFDU, &tx) || !JogSend(&tx, now))
    { g_dm_jog_stop_result = 2U; g_dm_jog_state = 8U; }
}

/* 返回0继续等、1收到新状态、5发送失败、6回复超时。 */
static uint32_t JogPoll(TickType_t now)
{
    uint32_t status, i;
    if (!s_pending) return 0U;
    if (!s_tx_done)
    {
        status = CAN_TransmitStatus(CAN2, s_mailbox);
        if (status == CAN_TxStatus_Ok)
        {
            s_tx_done = 1U;
            if(s_stage3_empty_target_pending &&
               (VehicleArm_Stage3EmptyHandoffActive() || VehicleArm_Stage3CarryActive()))
                g_dm_stage3_empty_target_sent=1U;
            s_stage3_empty_target_pending=0U;
        }
        else if (status == CAN_TxStatus_Failed ||
                 (TickType_t)(now - s_step) >= pdMS_TO_TICKS(30U)) return 5U;
    }
    if (!s_tx_done) return 0U;
    if (CAN_GetFlagStatus(CAN2, CAN_FLAG_FOV0) != RESET) return 6U;
    for (i = 0U; i < 3U && CAN_MessagePending(CAN2, CAN_FIFO0); i++)
    {
        CAN_Receive(CAN2, CAN_FIFO0, &g_dm_can2_last_rx);
        g_dm_jog_rx_count++;
        if (!DM_CAN2_ParseStatus(&g_dm_can2_last_rx, s_pmax, s_vmax, s_tmax, &s_feedback))
            continue;
        if (g_dm_jog_state == 6U && s_feedback.motor_state != 0U) continue;
        s_pending = 0U;
        s_mailbox = CAN_TxStatus_NoMailBox;
        g_dm_can2_position_rad = s_feedback.position_rad;
        g_dm_can2_position_deg = s_feedback.position_rad * JOG_DEG_PER_RAD;
        g_dm_can2_velocity_rad_s = s_feedback.velocity_rad_s;
        g_dm_can2_torque_nm = s_feedback.torque_nm;
        g_dm_can2_motor_state = s_feedback.motor_state;
        g_dm_can2_position_raw = s_feedback.position_raw;
        g_dm_can2_velocity_raw = s_feedback.velocity_raw;
        g_dm_can2_torque_raw = s_feedback.torque_raw;
        g_dm_can2_feedback_valid = 1U;
        g_dm_can2_feedback_tick = (uint32_t)now;
        s_motion_feedback_sequence++;
        if(VehicleArm_Stage3CarryActive() && g_dm_stage3_empty_target_sent &&
           VehicleArm_Stage3EmptyTargetPosted(s_point_goal) && s_feedback.motor_state==1U)
            g_dm_stage3_carry_target_feedback=1U;
        g_dm_jog_current_deg = g_dm_can2_position_deg;
        return 1U;
    }
    if ((TickType_t)(now - s_step) >= pdMS_TO_TICKS(100U)) return 6U;
    return 0U;
}

static uint32_t JogWithinLimits(void)
{
    float low = (s_start < s_target ? s_start : s_target) - 2.0F * JOG_RAD_PER_DEG;
    float high = (s_start > s_target ? s_start : s_target) + 2.0F * JOG_RAD_PER_DEG;
    g_dm_jog_tracking_error_deg = (s_reference - s_feedback.position_rad) * JOG_DEG_PER_RAD;
    if (s_feedback.motor_state > 1U) return 7U;
    /* 位置速度模式直接发最终目标，不能再套MIT参考跟随8度判停。
     * 用户指定参考速度300度/秒，不沿用旧低速0.5rad/s阈值。 */
    if (s_feedback.position_rad < low || s_feedback.position_rad > high) return 8U;
    return 0U;
}

static void JogReference(float reference, TickType_t now)
{
    CanTxMsg tx;
    s_reference = reference;
    g_dm_jog_reference_deg = reference * JOG_DEG_PER_RAD;
    if (!DM_CAN2_BuildPosVel(reference, s_speed, &tx) || !JogSendReference(&tx,now,reference)) JogStop(5U, now);
}

/* 到位后保持使能并周期重发目标，参考Tower_task；其他轴可顺序工作。 */
static void JogHoldingService(uint32_t ready, TickType_t now)
{
    uint32_t reply, reason;
    if (!ready) { JogStop(3U, now); return; }
    if ((TickType_t)(now - s_last_service) > pdMS_TO_TICKS((s_point_mode==6U || g_dm_integrated_owner)?100U:50U)) { JogStop(12U, now); return; }
    if (CAN2->ESR & CAN_ESR_BOFF) { JogStop(5U, now); return; }
    s_last_service = now;
    reply = JogPoll(now);
    if (reply >= 5U) { JogStop(reply, now); return; }
    if (reply != 1U) return;
    if (s_feedback.motor_state != 1U) { JogStop(7U, now); return; }
    reason = JogWithinLimits();
    if (reason) { JogStop(reason, now); return; }
    JogReference(s_target, now);
}

/* 归一化梯形位置比例：0..1 内 20% 加速、60% 匀速、20% 减速。
 * 峰值速度严格等于 1/(dur-ta)=1.25*平均速度，因此 dur 取 1.25*|Δ|/v 时峰值即为限速。 */
static float JogTrajFrac(float elapsed, float dur)
{
    float ta, va, f;
    if (!(dur > 0.01F)) return 1.0F;
    ta = dur * 0.2F;
    va = 1.0F / (dur - ta);
    if (elapsed <= 0.0F) return 0.0F;
    if (elapsed < ta) f = 0.5F * va * elapsed * elapsed;
    else if (elapsed < dur - ta) f = 0.5F * va * ta * ta + va * (elapsed - ta);
    else if (elapsed < dur) f = 1.0F - 0.5F * va * (dur - elapsed) * (dur - elapsed);
    else f = 1.0F;
    if (f < 0.0F) f = 0.0F;
    if (f > 1.0F) f = 1.0F;
    return f;
}
/* 常使能直改目标：电机已在位置速度模式且保持使能时，直接用最新反馈重算目标并下发单帧，
 * 省掉每次点位前的失能0xFD / 等新鲜读回 / 预置 / 使能0xFC 四步。
 * 任一校验不通过返回0，调用方回退到原失能-使能顺序，不跳过任何原有校验。 */
/* Only the exact first180/65 owner may use the user-approved -5 start.
 * Later commands retain -2; raw range, direction and motion checks stay intact. */
static uint32_t JogPointStartAllowed(float work, float goal)
{
    float lower=-2.0F;
    if(g_dm_initial_observe && g_dm_stage2_sync && g_dm_parallel_group_active &&
       !g_dm_parallel_group_go && goal==180.0F)lower=SOURCE_INITIAL_DM_START_MIN_DEG;
    return work>=lower && work<=(g_dm_parallel_group_active?272.0F:182.0F);
}
extern uint32_t VehicleArm_PositionChainActive(void);
static uint32_t JogFastRetarget(uint32_t request, TickType_t now)
{
    CanTxMsg tx;
    float goal, current_work_deg, delta_deg;
    if (g_dm_point_enable != 1U) { g_dm_fast_retarget_refused++; return 0U; }
    if (!(g_dm_posvel_speed_deg_s > 0.0F && g_dm_posvel_speed_deg_s <= DM_CAN2_POSVEL_SPEED_DEG_S))
    { g_dm_fast_retarget_refused++; return 0U; }
    if (!g_dm_can2_feedback_valid ||
        (TickType_t)(now - (TickType_t)g_dm_can2_feedback_tick) > pdMS_TO_TICKS(100U))
    { g_dm_fast_retarget_refused++; return 0U; }
    if (g_dm_can2_state != 4U || g_dm_can2_result != 1U ||
        g_dm_can2_ctrl_mode != DM_CAN2_MODE || g_dm_can2_motor_state != 1U)
    { g_dm_fast_retarget_refused++; return 0U; }
    if (CAN2->ESR & CAN_ESR_BOFF) { g_dm_fast_retarget_refused++; return 0U; }
    if (!(VehicleArm_PositionChainActive() && g_dm_parallel_group_active &&
          !g_dm_jog_first_fault && JogAbs(s_target-g_dm_can2_position_rad)<=3.0F*JOG_RAD_PER_DEG) &&
        JogAbs(g_dm_can2_velocity_rad_s) > 0.5F) { g_dm_fast_retarget_refused++; return 0U; }
    goal = request == 6U ? 0.0F : (request == 4U ? g_dm_pick_target_deg : g_dm_place_target_deg);
    if (!(goal >= 0.0F && goal <= (g_dm_parallel_group_active ? 270.0F : 180.0F)))
    { g_dm_fast_retarget_refused++; return 0U; }
    s_pmax = g_dm_can2_pmax;
    current_work_deg = DM_CAN2_DisplayRelativeDeg(g_dm_can2_position_rad * JOG_DEG_PER_RAD);
    delta_deg = goal - current_work_deg;
    if (!JogPointStartAllowed(current_work_deg,goal))
    { g_dm_fast_retarget_refused++; return 0U; }
    if (request == 4U && delta_deg < -0.1F) { g_dm_fast_retarget_refused++; return 0U; }
    if (request == 5U && delta_deg > 0.1F) { g_dm_fast_retarget_refused++; return 0U; }
    s_start = g_dm_can2_position_rad;
    s_target = s_start + delta_deg * JOG_RAD_PER_DEG;
    if (!(s_start > -s_pmax && s_start < s_pmax && s_target > -s_pmax && s_target < s_pmax))
    { g_dm_fast_retarget_refused++; return 0U; }
    g_dm_posvel_latched_speed_deg_s = g_dm_posvel_speed_deg_s;
    s_speed = g_dm_posvel_latched_speed_deg_s * JOG_RAD_PER_DEG;
    s_point_mode = request;
    s_point_goal = goal;
    g_dm_point_latched_deg = goal;
    s_source_smooth = 0U;
    /* 梯形参考：峰值速度必须留出跟踪余量。
     * 峰值 = Δ/(dur*0.8)，取峰值=0.7*限速 -> dur = Δ/(0.56*v)；此时电机能跟上，末端无大误差可爬。
     * 首版取峰值=限速(300°/s)时电机追不上，滞后更大反而更慢(1646->1927ms)，故改为0.7限速。 */
    /* 实测：位置速度模式的有效比例增益 Kp≈5/s(τ≈200ms)，任何参考斜坡都追不上——
     * 峰值=限速时 1646->1927ms，峰值=0.7限速时 1646->2083ms，均更慢。
     * 直接下发最终目标对该控制器已是最优(带速度限幅的bang-bang)，故禁用梯形。
     * 要真正消掉末端爬行只能换 MIT 模式带 kp/kd。 */
    s_fast_dur = 0.0F;
    s_fast_traj = 0U;
    s_reference = s_start;
    g_dm_jog_reference_deg = s_start * JOG_DEG_PER_RAD;
    g_dm_jog_start_deg = s_start * JOG_DEG_PER_RAD;
    g_dm_jog_current_deg = g_dm_jog_start_deg;
    g_dm_jog_target_deg = s_target * JOG_DEG_PER_RAD;
    g_dm_jog_tracking_error_deg = 0.0F;
    g_dm_jog_result = 0U;
    g_dm_jog_stop_result = 0U;
    g_dm_jog_elapsed_ms = 0U;
    g_dm_jog_first_fault = 0U;
    s_settled = 0U;
    s_last_settle_sequence = s_motion_feedback_sequence;
    s_pending = 0U;
    s_enable_possible = 0U;
    g_dm_posvel_holding = 0U;
    s_move_started = now;
    s_last_service = now;
    g_dm_jog_state = 4U;
    g_dm_fast_retarget_count++;
    /* Stage2 caches the real goal; existing state3 holds the current position. */
    if(g_dm_stage2_sync && g_dm_parallel_group_active && !g_dm_parallel_group_go){
        s_enable_possible=1U;g_dm_jog_state=3U;JogReference(s_start,now);return 1U;
    }
    if (!DM_CAN2_BuildPosVel(s_target, s_speed, &tx) || !JogSendReference(&tx,now,s_target))
    { JogStop(5U, now); return 1U; }
    return 1U;
}
static void JogService(uint32_t ready, uint32_t busy)
{
    TickType_t now = xTaskGetTickCount();
    uint32_t request = g_dm_jog_request, reply, reason;
    uint32_t loaded_stop = VehicleArm_Stage3GroupStopPending();
    float current_work_deg, delta_deg;
    CanTxMsg tx;
    g_dm_jog_request = 0U;
    /* CAN2 先于回收组运行；STOP 先清目标，再进入原停机流程。 */
    if (loaded_stop)
    {
        if (g_dm_jog_state == 6U) {s_queued_request = 0U;request = 0U;}
        else if (request == 4U || request == 5U || s_queued_request || DM_CAN2_JogIsBusy())
            request = 3U;
    }
    if (request == 3U) {s_queued_request = 0U;g_dm_initial_observe=0U;}
    if (request == 0U && s_queued_request && !DM_CAN2_JogIsBusy() && !s_enable_possible)
    { request = s_queued_request; s_queued_request = 0U; }
    if (request == 3U && (loaded_stop || DM_CAN2_JogIsBusy() || s_enable_possible || g_dm_posvel_holding || g_dm_can2_motor_state==1U))
    {
        s_clean_done = 0U; JogStop(2U, now);
        /* 若目标未发送，原 STOP 可直接结束；仍要求当前真实失能反馈。 */
        if (loaded_stop && !s_enable_possible && g_dm_jog_state==8U &&
            g_dm_can2_feedback_valid && g_dm_can2_motor_state==0U &&
            (TickType_t)(now-g_dm_can2_feedback_tick)<pdMS_TO_TICKS(100U))g_dm_jog_stop_result=1U;
        return;
    }
    if((request==4U || request==5U) && ready && !busy &&
       VehicleArm_PositionChainActive() && g_dm_parallel_group_active && !g_dm_jog_first_fault &&
       (g_dm_jog_state==4U || g_dm_jog_state==5U) &&
       JogAbs(s_target-g_dm_can2_position_rad)<=3.0F*JOG_RAD_PER_DEG){
        if(JogFastRetarget(request,now))return;
    }
    if (g_dm_posvel_holding)
    {
        if (request == 1U || request == 2U || request == 4U || request == 5U || request == 6U)
        {
            if (!ready || busy) { g_dm_jog_result = 3U; return; }
            /* 新目标沿用先失能/读当前位置/预置/使能顺序，不在带电状态切模式。 */
            /* 常使能直改目标优先；条件不满足才退回原失能/使能顺序。 */
            if ((request == 4U || request == 5U || request == 6U) && JogFastRetarget(request, now)) return;
            s_queued_request = request; JogStop(2U, now); return;
        }
        JogHoldingService(ready, now); return;
    }
    if (!DM_CAN2_JogIsBusy())
    {
        extern volatile uint32_t g_rough_state;
        if (request != 1U && request != 2U && request != 4U && request != 5U && request != 6U &&
            !(request==7U && g_rough_state==7U)) return;
        if (!ready || busy || s_enable_possible)
        { g_dm_jog_state = 8U; g_dm_jog_result = 3U; return; }
        s_mode_pending = 0U; s_mode_attempted = 0U; g_dm_mode_change_state = 0U;
        if (!(g_dm_posvel_speed_deg_s > 0.0F && g_dm_posvel_speed_deg_s <= DM_CAN2_POSVEL_SPEED_DEG_S))
        { g_dm_jog_state = 8U; g_dm_jog_result = 13U; return; }
        g_dm_posvel_latched_speed_deg_s = g_dm_posvel_speed_deg_s;
        s_speed = g_dm_posvel_latched_speed_deg_s * JOG_RAD_PER_DEG;
        s_point_mode = (request >= 4U) ? request : 0U;
        s_source_smooth=(g_dm_source_smooth && (request==4U || request==5U))?1U:0U;
        if (s_point_mode && s_point_mode!=7U)
        {
            if (g_dm_point_enable != 1U)
            { g_dm_jog_state = 8U; g_dm_jog_result = 3U; return; }
            s_point_goal = request == 6U ? 0.0F : (request == 4U ? g_dm_pick_target_deg : g_dm_place_target_deg);
            /* 0到180度仅为本轮调试候选区，不是实测安全机械限位。含NaN/Inf拒绝。 */
            if (!(s_point_goal >= 0.0F && s_point_goal <= (g_dm_parallel_group_active?270.0F:180.0F)))
            { g_dm_jog_state = 8U; g_dm_jog_result = 13U; return; }
            g_dm_point_latched_deg = s_point_goal;
        }
        s_sign = request == 1U ? 1 : -1;
        s_started = now;
        s_last_service = now;
        s_cycle = g_dm_can2_read_cycle;
        s_clean_done = 0U;
        s_settled = 0U;
        s_pending = 0U;
        g_dm_jog_result = 0U;
        g_dm_jog_stop_result = 0U;
        g_dm_jog_tx_count = 0U;
        g_dm_jog_rx_count = 0U;
        g_dm_jog_elapsed_ms = 0U;
        g_dm_jog_state = 1U;
        g_dm_can2_read_request = 2U;
        return;
    }
    /* 忙时新启动请求直接消费，不排队、不延长动作时间；点位参数已锁存。 */
    if (g_dm_jog_state != 6U)
    {
        if (!ready || busy || (s_point_mode && g_dm_point_enable != 1U))
        { JogStop(3U, now); return; }
        /* 用户指定：动作/到位等待不设总期限，显式停止仍可中止。 */
        if (g_dm_jog_state > 1U &&
            (TickType_t)(now - s_last_service) > pdMS_TO_TICKS((s_point_mode==6U || g_dm_integrated_owner)?100U:50U))
        { JogStop(12U, now); return; }
        if (g_dm_jog_state > 1U && (CAN2->ESR & CAN_ESR_BOFF))
        { JogStop(5U, now); return; }
    }
    s_last_service = now;

    if (s_mode_pending)
    {
        if (s_mode_pending == 1U)
        {
            reply = CAN_TransmitStatus(CAN2, s_mailbox);
            if (reply == CAN_TxStatus_Failed ||
                (reply != CAN_TxStatus_Ok && (TickType_t)(now - s_step) >= pdMS_TO_TICKS(30U)))
            { s_mode_pending = 0U; JogStop(5U, now); return; }
            if (reply != CAN_TxStatus_Ok) return;
            s_pending = 0U; s_mailbox = CAN_TxStatus_NoMailBox;
            s_mode_pending = 2U; s_mode_tick = now;
        }
        if ((TickType_t)(now - s_mode_tick) < pdMS_TO_TICKS((s_point_mode==6U || g_dm_integrated_owner)?100U:50U)) return;
        s_mode_pending = 0U; s_cycle = g_dm_can2_read_cycle;
        g_dm_can2_read_request = 2U;
        g_dm_mode_change_state = 2U;
        return;
    }
    if (g_dm_jog_state == 1U)
    {
        if (g_dm_can2_read_cycle == s_cycle || g_dm_can2_state != 4U)
        {
            if (g_dm_can2_state == 5U ||
                (TickType_t)(now - s_started) > pdMS_TO_TICKS(2500U)) JogStop(4U, now);
            return;
        }
        if (g_dm_can2_result != 1U || g_dm_can2_valid_mask != 7U ||
            g_dm_can2_range_mask != 7U || !g_dm_can2_feedback_valid ||
            (TickType_t)(now - (TickType_t)g_dm_can2_feedback_tick) > pdMS_TO_TICKS(100U) ||
            g_dm_can2_esc_id != 1U || g_dm_can2_master_id != 0U ||
            (g_dm_can2_ctrl_mode != 1U && g_dm_can2_ctrl_mode != DM_CAN2_MODE) || g_dm_can2_motor_state != 0U ||
            JogAbs(g_dm_can2_pmax - 12.5F) > 0.001F ||
            JogAbs(g_dm_can2_vmax - 30.0F) > 0.001F ||
            JogAbs(g_dm_can2_tmax - 10.0F) > 0.001F ||
            JogAbs(g_dm_can2_velocity_rad_s) > 0.035F)
        { JogStop(11U, now); return; }
        if (g_dm_can2_ctrl_mode != DM_CAN2_MODE)
        {
            if (s_mode_attempted) { g_dm_mode_change_state = 4U; JogStop(15U, now); return; }
            /* 当前新鲜状态已确认失能且零速，只切RAM模式，不保存Flash/零点。 */
            s_mode_attempted = 1U; g_dm_mode_change_state = 1U;
            DM_CAN2_CancelRead();
            if (!DM_CAN2_BuildMode2(&tx) || !JogSend(&tx, now)) { JogStop(5U, now); return; }
            s_mode_pending = 1U; return;
        }
        g_dm_mode_change_state = 3U;
        s_pmax = g_dm_can2_pmax;
        s_vmax = g_dm_can2_vmax;
        s_tmax = g_dm_can2_tmax;
        s_start = g_dm_can2_position_rad;
        if(s_point_mode==7U){
            /* Re-read the unwrapped rotor angle and preload it before enabling. */
            extern volatile uint32_t g_rough_state;
            float yaw=DM_CAN2_DisplayRelativeDeg(s_start*JOG_DEG_PER_RAD);
            if(g_rough_state!=7U || !(yaw>=0.0F && yaw<=270.0F)){
                JogStop(14U,now);return;
            }
            s_target=s_start;g_dm_point_latched_deg=yaw;
        }
        else if (s_point_mode)
        {
            /* 从本次新鲜原始反馈选同一工作分支，沿本轮人工确认的半圈区域计算。
             * 不能用保存的raw角直接下发，也不能据此推断掉电转轴后的线束圈数。
             * 起点留2度调试余量，4仅逆时针/近同点，5仅顺时针/近同点。 */
            if(s_point_mode==6U)
            {
                /* 请求6只由按键启动流程发起，逆时针到显示零，不走旧顺时针放料路径。 */
                {float raw=s_start*JOG_DEG_PER_RAD;float work=fmodf(raw-DM_CAN2_LEFT_ZERO_DEG,360.0f);if(work<0)work+=360;
                 g_dm_startup_raw_mdeg=(int32_t)(raw*1000.0f);g_dm_startup_work_mdeg=(int32_t)(work*1000.0f);}
                if(!DM_CAN2_StartupCwDelta(s_start*JOG_DEG_PER_RAD,DM_CAN2_LEFT_ZERO_DEG,&delta_deg))
                {JogStop(14U,now);return;}
            }
            else
            {
            current_work_deg = DM_CAN2_DisplayRelativeDeg(s_start * JOG_DEG_PER_RAD);
            delta_deg = s_point_goal - current_work_deg;
            if (!JogPointStartAllowed(current_work_deg,s_point_goal) ||
                (s_point_mode == 4U && delta_deg < -0.1F) ||
                (s_point_mode == 5U && delta_deg > 0.1F))
            { JogStop(14U, now); return; }
            }
            s_target = s_start + delta_deg * JOG_RAD_PER_DEG;
        }
        else s_target = s_start + (float)s_sign * DM_CAN2_JOG_DEG * JOG_RAD_PER_DEG;
        if (!(s_start > -s_pmax && s_start < s_pmax && s_target > -s_pmax && s_target < s_pmax))
        { JogStop(11U, now); return; }
        if(s_source_smooth){
            s_source_duration=SourcePrep_Duration((s_target-s_start)*JOG_DEG_PER_RAD,
                g_dm_posvel_latched_speed_deg_s,g_dm_source_accel_deg_s2);
            if(!(s_source_duration>0)){JogStop(13U,now);return;}
        }
        g_dm_jog_start_deg = s_start * JOG_DEG_PER_RAD;
        g_dm_jog_target_deg = s_target * JOG_DEG_PER_RAD;
        g_dm_jog_current_deg = g_dm_jog_start_deg;
        /* 先预置新读到的当前位置，再使能；不发送0度目标。 */
        s_enable_possible = 1U;
        g_dm_jog_state = 2U;
        s_reference = s_start;
        g_dm_jog_reference_deg = g_dm_jog_start_deg;
        if (!DM_CAN2_BuildPosVel(s_start, 0.0F, &tx) ||
            !JogSend(&tx, now)) JogStop(5U, now);
        return;
    }

    reply = JogPoll(now);
    if (g_dm_jog_state == 6U)
    {
        if (reply == 1U)
        {
            s_enable_possible = 0U;
            g_dm_jog_stop_result = 1U;
            g_dm_jog_state = (s_clean_done && g_dm_jog_result == 1U) ? 7U : 8U;
        }
        else if (reply >= 5U || (TickType_t)(now - s_step) > pdMS_TO_TICKS(200U))
        {
            if (s_pending && s_mailbox <= 2U) CAN_CancelTransmit(CAN2, s_mailbox);
    s_stage3_empty_target_pending=0U;
            s_pending = 0U;
            g_dm_jog_stop_result = 2U;
            if (g_dm_jog_result == 1U) g_dm_jog_result = (reply == 5U) ? 5U : 6U;
            g_dm_jog_state = 8U;
        }
        return;
    }
    if (reply >= 5U) { JogStop(reply, now); return; }
    if (reply != 1U) return;
    if ((g_dm_jog_state == 4U || g_dm_jog_state == 5U) &&
        s_feedback.motor_state != 1U) { JogStop(7U, now); return; }
    reason = JogWithinLimits();
    if (reason) { JogStop(reason, now); return; }
    if (g_dm_jog_state == 2U)
    {
        if (s_feedback.motor_state != 0U) { JogStop(7U, now); return; }
        g_dm_jog_state = 3U;
        if (!DM_CAN2_BuildSwitch(0xFCU, &tx) || !JogSend(&tx, now)) JogStop(5U, now);
        return;
    }
    if (g_dm_jog_state == 3U)
    {
        if (s_feedback.motor_state != 1U) { JogStop(7U, now); return; }
        if(s_point_mode==6U && !g_dm_startup_go){JogReference(s_start,now);return;}
        if(s_source_smooth && !g_dm_source_go){JogReference(s_start,now);return;}
        if(g_dm_parallel_group_active && !g_dm_parallel_group_go){JogReference(s_start,now);return;}
        s_move_started = now;
        s_last_settle_sequence = s_motion_feedback_sequence;
        g_dm_jog_state = 4U;
    }
    if (g_dm_jog_state == 4U || g_dm_jog_state == 5U)
    {
        g_dm_jog_elapsed_ms = (uint32_t)((now - s_move_started) * portTICK_PERIOD_MS);
        const uint32_t carrier=g_dm_parallel_group_active && g_dm_carrier_yaw_arrival;
        const float tolerance=(carrier?VEHICLE_CARRIER_YAW_DONE_DEG:3.0F)*JOG_RAD_PER_DEG;
        const uint32_t fresh=(TickType_t)(now-g_dm_can2_feedback_tick)<pdMS_TO_TICKS(100U);
        const uint32_t settled=JogAbs(s_target - s_feedback.position_rad) <= tolerance &&
            (carrier || JogAbs(s_feedback.velocity_rad_s) <= 0.035F);
        if (!carrier) {
            s_settled=settled?s_settled+1U:0U;
        } else if (!fresh || !g_dm_can2_feedback_valid || s_feedback.motor_state!=1U) {
            s_settled=0U;
            s_last_settle_sequence=s_motion_feedback_sequence;
        } else if (s_last_settle_sequence!=s_motion_feedback_sequence) {
            s_last_settle_sequence=s_motion_feedback_sequence;
            s_settled=settled?s_settled+1U:0U;
        }
        if (s_settled >= (carrier?1U:15U) && (!s_source_smooth || (float)g_dm_jog_elapsed_ms*.001f>=s_source_duration))
        {
            /* 完成并保持，状态7不再代表失能；停止回复单独由request3取得。 */
            g_dm_jog_state = 7U; g_dm_jog_result = 1U;
            g_dm_posvel_holding = 1U; JogReference(s_target, now); return;
        }
        /* 实测：把运动中的设点重发降到 24ms（无论是否限制在升降运动期间）都会让 DM 点位无法收敛/
         * SPF 组超时，故恢复 12ms 原节拍，不再做分频。 */
        if(s_fast_traj){
            float el=(float)g_dm_jog_elapsed_ms*.001f;
            if(el<s_fast_dur){JogReference(s_start+(s_target-s_start)*JogTrajFrac(el,s_fast_dur),now);return;}
            s_fast_traj=0U;
        }
        if(s_source_smooth){
            float ratio=(float)g_dm_jog_elapsed_ms*.001f/s_source_duration;
            JogReference(s_start+(s_target-s_start)*SourcePrep_Smooth(ratio),now);
        }else JogReference(s_target,now);
    }
}

/* 同圈工作分支：显示使用；人工准入的点位调试再结合新鲜原始角及范围/方向检查使用。 */
static float DM_CAN2_DisplayRelativeDeg(float raw_deg)
{
    float relative = fmodf(raw_deg - DM_CAN2_LEFT_ZERO_DEG + 90.0F, 360.0F);
    if (relative < 0.0F) relative += 360.0F;
    return relative - 90.0F;
}

void DM_CAN2_ModuleService(uint32_t ready, uint32_t busy)
{
    if ((g_dm_jog_state >= 2U && g_dm_jog_state <= 6U) || g_dm_posvel_holding)
        g_dm_can2_read_request = 0U;
    else DM_CAN2_Service(ready, busy);
    JogService(ready, busy);
    /* 与只读/试转的最新反馈统一更新；仅显示，不进入运动目标或限幅。 */
    if (g_dm_can2_feedback_valid == 1U)
        g_dm_can2_logical_position_deg = DM_CAN2_DisplayRelativeDeg(g_dm_can2_position_deg);
    else
        g_dm_can2_logical_position_deg = 0.0F;
}
