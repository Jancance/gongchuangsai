/* Standalone no-radar field trial. Included by app_zone2.c. */
#include "motion_profile.h"

enum { LINK_RIGHT1=1U, LINK_TURN, LINK_OVERLAP, LINK_RIGHT2, LINK_ZERO, LINK_DONE };
#define LINK_WHEEL_LIMIT_RPM 210U
#define LINK_YAW_HARD_DPS 280.0f
#define LINK_DISTANCE_MM 1000.0f
#define LINK_BATCH_MS FUSION_MOTION_FEEDBACK_PERIOD_MS

volatile struct {
    uint32_t stage, first_ms, turn_ms, second_ms, turn_settled_ms, zero_ms, done_ms;
    uint32_t angle_peaks, wheel_peaks[4], fault_wheel, stop_mask;
    float target_x_mm, target_y_mm, error_x_mm, error_y_mm, error_yaw_deg;
    float correction_x_mm_s, correction_y_mm_s, turn_rpm, peak_angle_dps, peak_wheel_rpm;
} g_right_turn_right;
static MotionProfile s_link_profile;
static FusionPoint s_link_origin, s_link_corner, s_link_goal, s_link_right1, s_link_right2;
static float s_link_yaw0, s_link_yaw1, s_link_hwt_yaw1;
static uint32_t s_link_motion_ms, s_link_profile_ms, s_link_stage, s_link_stable, s_link_yaw_stamp;
static uint32_t s_link_wheel_stamp[4], s_link_wheel_high[4], s_link_yaw_high;
static volatile uint32_t s_link_cancel;

static uint32_t link_peak(float value, float soft, float hard, uint32_t timestamp,
    uint32_t *last, uint32_t *high, volatile uint32_t *count)
{
    if (timestamp==*last) return 0U;
    *last=timestamp;
    if (value>=hard || (*high && value>soft)) return 1U;
    *high=value>soft;
    *count+=*high;
    return 0U;
}

static uint32_t link_feedback(const ChassisZone2CanStatus *can,const AppHeadingSource *heading)
{
    float rate=fabsf(heading->rate_dps);
    uint32_t i;
    g_right_turn_right.peak_angle_dps=fmaxf(g_right_turn_right.peak_angle_dps,rate);
    if (link_peak(rate,245.0f,LINK_YAW_HARD_DPS,heading->rate_ms,&s_link_yaw_stamp,
        &s_link_yaw_high,&g_right_turn_right.angle_peaks)) return 0U;
    for (i=0U;i<4U;i++) {
        float rpm=fabsf((float)can->wheel_decirpm[i])*0.1f;
        g_right_turn_right.peak_wheel_rpm=fmaxf(g_right_turn_right.peak_wheel_rpm,rpm);
        if (link_peak(rpm,230.0f,260.0f,can->wheel_ms[i],&s_link_wheel_stamp[i],
            &s_link_wheel_high[i],&g_right_turn_right.wheel_peaks[i])) {
            g_right_turn_right.fault_wheel=i+1U;
            return 0U;
        }
    }
    return 1U;
}

static float link_position(int32_t ms)
{
    MotionProfileSample sample;
    (void)MotionProfile_Sample(&s_link_profile,0.001f*(float)(ms>0?ms:0),&sample);
    return sample.position_mm;
}

static uint32_t link_commands(const ChassisZone2CanStatus *can,const FusionObservation *pose,
    float turn_rpm, ChassisMotorCommand commands[4])
{
    uint32_t i;
    const uint32_t first=s_link_stage==LINK_RIGHT1, turning_only=s_link_stage==LINK_TURN;
    const FusionPoint start=first?s_link_origin:s_link_corner;
    const FusionPoint direction=first?s_link_right1:s_link_right2;
    const int32_t capture=(int32_t)(pose->sample_ms-s_link_profile_ms);
    const int32_t next=(int32_t)(can->next_batch_ms-s_link_profile_ms);
    const float position=turning_only?0.0f:link_position(capture);
    const float angle=pose->heading_deg*ZONE2_DEG_TO_RAD;
    const float c=cosf(angle),s=sinf(angle);
    const float ref_x=start.x_mm+position*direction.x_mm;
    const float ref_y=start.y_mm+position*direction.y_mm;
    float dx=2.0f*(ref_x-pose->position.x_mm),dy=2.0f*(ref_y-pose->position.y_mm);
    const float magnitude=hypotf(dx,dy);
    ChassisWheelSpeeds wheels={{0}};
    float peak=0.0f,scale=1.0f;

    if (magnitude>30.0f) { dx*=30.0f/magnitude; dy*=30.0f/magnitude; }
    g_right_turn_right.target_x_mm=ref_x;
    g_right_turn_right.target_y_mm=ref_y;
    g_right_turn_right.error_x_mm=ref_x-pose->position.x_mm;
    g_right_turn_right.error_y_mm=ref_y-pose->position.y_mm;
    for (i=0U;i<4U;i++) {
        ChassisWheelSpeeds translation;
        int32_t slot=next+(int32_t)i*20;
        float v=turning_only?0.0f:(link_position(slot+(int32_t)LINK_BATCH_MS)-link_position(slot))/
            (0.001f*(float)LINK_BATCH_MS);
        const float x=v*direction.x_mm+dx,y=v*direction.y_mm+dy;
        const ChassisBodyVelocity body={c*x+s*y,-s*x+c*y,0.0f};
        if (!Chassis_Inverse(&g_chassis_geometry,&body,FLT_MAX,&translation,0)) return 0U;
        wheels.rpm[i]=translation.rpm[i];
        peak=fmaxf(peak,fabsf(wheels.rpm[i]));
    }
    if (peak>LINK_WHEEL_LIMIT_RPM-fabsf(turn_rpm))
        scale=(LINK_WHEEL_LIMIT_RPM-fabsf(turn_rpm))/peak;
    for (i=0U;i<4U;i++)
        wheels.rpm[i]=scale*wheels.rpm[i]+((i&1U)?turn_rpm:-turn_rpm);

    g_right_turn_right.correction_x_mm_s=scale*dx;
    g_right_turn_right.correction_y_mm_s=scale*dy;
    g_right_turn_right.turn_rpm=turn_rpm;
    return Chassis_EncodeEmm(&wheels,LINK_WHEEL_LIMIT_RPM,commands);
}

static void link_start(const ChassisZone2CanStatus *can,const FusionObservation *pose,
    const AppHeadingSource *heading)
{
    float yaw=pose->heading_deg*ZONE2_DEG_TO_RAD;
    s_link_origin=pose->position;
    s_link_right1=(FusionPoint){sinf(yaw),-cosf(yaw)};
    s_link_right2=(FusionPoint){cosf(yaw),sinf(yaw)};
    s_link_corner=(FusionPoint){pose->position.x_mm+LINK_DISTANCE_MM*s_link_right1.x_mm,
        pose->position.y_mm+LINK_DISTANCE_MM*s_link_right1.y_mm};
    s_link_goal=(FusionPoint){s_link_corner.x_mm+LINK_DISTANCE_MM*s_link_right2.x_mm,
        s_link_corner.y_mm+LINK_DISTANCE_MM*s_link_right2.y_mm};
    s_link_yaw0=pose->heading_deg;
    s_link_yaw1=remainderf(s_link_yaw0+90.0f,360.0f);
    /* The initial stationary pose pairs the map and live HWT headings. */
    s_link_hwt_yaw1=remainderf(heading->yaw_deg+90.0f,360.0f);
    s_link_motion_ms=s_link_profile_ms=can->next_batch_ms;
    s_link_stage=LINK_RIGHT1;
    g_right_turn_right.first_ms=s_link_motion_ms;
    s_zone2_heading_controller=(HeadingHoldController){0};
    g_zone2_phase=ZONE2_TRACK;
}

static void link_batch(const ChassisZone2CanStatus *can,const FusionObservation *pose,
    const AppHeadingSource *heading)
{
    ChassisMotorCommand commands[4];
    float turn=0.0f,angle_error;
    if (s_generation && (can->ack_generation!=s_generation || can->ack_mask!=0x0FU ||
        can->tx_complete_mask!=0x0FU)) {
        fail(ZONE2_FAULT_BACKEND);
        return;
    }
    if (s_link_stage==LINK_RIGHT1 && link_position((int32_t)(pose->sample_ms-s_link_profile_ms))>=LINK_DISTANCE_MM &&
        hypotf(s_link_corner.x_mm-pose->position.x_mm,s_link_corner.y_mm-pose->position.y_mm)<=2.5f &&
        hypotf(pose->vx_mm_s,pose->vy_mm_s)<=20.0f &&
        fabsf(HeadingController_ErrorDeg(s_link_yaw0,pose->heading_deg))<=1.0f) {
        s_link_stage=LINK_TURN;
        g_right_turn_right.turn_ms=can->next_batch_ms;
    }
    angle_error=0.0f;
    if (s_link_stage==LINK_TURN || s_link_stage==LINK_OVERLAP)
        angle_error=HeadingController_ErrorDeg(s_link_hwt_yaw1,heading->yaw_deg);
    if (s_link_stage==LINK_TURN && fabsf(angle_error)<=15.0f) {
        s_link_stage=LINK_OVERLAP;
        s_link_profile_ms=can->next_batch_ms;
        g_right_turn_right.second_ms=s_link_profile_ms;
    }
    if (s_link_stage==LINK_TURN || s_link_stage==LINK_OVERLAP) {
        turn=angle_error>0.5f?
            fminf((float)LINK_WHEEL_LIMIT_RPM,floorf(2.5f*angle_error/(6.0f*77.0f/418.0f)+0.5f)):0.0f;
        if (s_link_stage==LINK_OVERLAP && angle_error<=0.8f && fabsf(heading->rate_dps)<=1.0f) {
            if (!s_link_stable) s_link_stable=pose->now_ms;
            if (pose->now_ms-s_link_stable>=300U) {
                s_link_stage=LINK_RIGHT2;
                g_right_turn_right.turn_settled_ms=pose->now_ms;
                s_zone2_heading_controller=(HeadingHoldController){0};
            }
        } else s_link_stable=0U;
    }
    if (s_link_stage==LINK_RIGHT1 || s_link_stage==LINK_RIGHT2) {
        if (!HeadingController_HoldStepRoute(&s_zone2_heading_controller,
            s_link_stage==LINK_RIGHT1?s_link_yaw0:s_link_yaw1,pose->heading_deg,heading->rate_dps,
            pose->now_ms,APP_SPEED_TRIAL160_RIGHT_HEADING_KP_RPM_PER_DEG,
            APP_SPEED_TRIAL160_RIGHT_HEADING_KD_RPM_PER_DPS,
            (float)APP_SPEED_TRIAL160_HEADING_MAX_RPM,&turn,&angle_error)) {
            fail(ZONE2_FAULT_SOURCE);
            return;
        }
    }
    if (s_link_stage==LINK_RIGHT2 && link_position((int32_t)(pose->sample_ms-s_link_profile_ms))>=LINK_DISTANCE_MM &&
        hypotf(s_link_goal.x_mm-pose->position.x_mm,s_link_goal.y_mm-pose->position.y_mm)<=2.5f &&
        fabsf(angle_error)<=1.0f) {
        g_right_turn_right.zero_ms=can->next_batch_ms;
        s_link_stage=LINK_ZERO;
        g_zone2_phase=ZONE2_SECTION_ZERO;
    }
    g_right_turn_right.stage=s_link_stage;
    g_right_turn_right.error_yaw_deg=angle_error;
    if (s_link_stage==LINK_ZERO) {
        if (!submit_zero(can)) { fail(ZONE2_FAULT_BACKEND); return; }
    } else if (!link_commands(can,pose,turn,commands) ||
        !ChassisAuto_Zone2SubmitAt(ZONE2_RUN_ID,s_session,can->ack_generation+1U,
            can->next_batch_ms,commands)) {
        fail(ZONE2_FAULT_REFERENCE);
        return;
    }
    s_generation=can->ack_generation+1U;
}

static void link_step(const ChassisZone2CanStatus *can,const FusionObservation *pose,
    const AppHeadingSource *heading,uint32_t observed,uint32_t now)
{
    if (s_link_cancel) { fail(ZONE2_FAULT_HEALTH); return; }
    if (g_zone2_phase==ZONE2_PREPARE) {
        const MotionProfileLimits limits={750.0f,2500.0f,12000.0f};
        ChassisAutoStatus backend;
        ChassisZone2CanStatus begun;
        if (now-s_begin_ms>=ZONE2_WAIT_READY_MS) { fail(ZONE2_FAULT_DEADLINE); return; }
        if (!observed) return;
        if (!MotionProfile_Prepare(&s_link_profile,LINK_DISTANCE_MM,&limits) ||
            !ChassisAuto_ReadStatus(&backend) || backend.active ||
            !ChassisAuto_Zone2Begin(ZONE2_RUN_ID,backend.session)) {
            fail(ZONE2_FAULT_BACKEND);
            return;
        }
        ChassisAuto_Zone2Read(&begun);
        s_session=begun.session; s_power_epoch=begun.power_epoch;
        g_zone2_phase=ZONE2_ZERO;
        return;
    }

    if (can->session!=s_session || can->power_epoch!=s_power_epoch || can->cause ||
        can->state==CHASSIS_AUTO_FAULT || can->state==CHASSIS_AUTO_CANCELLED) {
        fail(ZONE2_FAULT_BACKEND);
        return;
    }
    if (!observed) { fail(ZONE2_FAULT_SOURCE); return; }
    if ((s_link_stage && (int32_t)(now-s_link_motion_ms)>=15000) ||
        (!s_link_stage && now-s_begin_ms>=ZONE2_WAIT_READY_MS)) {
        fail(ZONE2_FAULT_DEADLINE); return;
    }
    if (g_zone2_phase==ZONE2_STOP) {
        if (can->state==CHASSIS_AUTO_DONE && can->result==1U && can->wheel_quiet &&
            quiet_since(pose,heading,can->stop_ack_ms)) {
            g_right_turn_right.stop_mask=0x0FU;
            if (!ChassisAuto_Zone2Disarm()) { fail(ZONE2_FAULT_BACKEND); return; }
            s_primed=0U;
            RadarZoneSwitch_Unlock();
            g_right_turn_right.stage=LINK_DONE;
            g_right_turn_right.done_ms=now;
            g_zone2_phase=ZONE2_DONE;
        }
        return;
    }
    if (!link_feedback(can,heading)) { fail(ZONE2_FAULT_BACKEND); return; }
    if (!can->ready) return;
    if (g_zone2_phase==ZONE2_ZERO) {
        if (!can->zero_confirmed || !quiet_since(pose,heading,can->zero_ack_ms)) {
            if (!submit_zero(can)) fail(ZONE2_FAULT_BACKEND);
            return;
        }
        link_start(can,pose,heading);
    }
    if (g_zone2_phase==ZONE2_SECTION_ZERO && can->zero_confirmed &&
        quiet_since(pose,heading,can->zero_ack_ms)) {
        if (!ChassisAuto_RequestStop()) { fail(ZONE2_FAULT_BACKEND); return; }
        g_zone2_phase=ZONE2_STOP;
        return;
    }
    link_batch(can,pose,heading);
}
