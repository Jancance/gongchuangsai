#include "app_config.h"

#if APP_ZONE2_NAV_ENABLE
#include "app_zone2.h"
#include "app_can_diagnostics.h"
#include "app_odometry.h"
#include "boot_ready_link.h"
#include "buzzer.h"
#include "can.h"
#include "chassis_auto_test.h"
#include "freertos_hooks.h"
#include "heading_source.h"
#include "heading_controller.h"
#include "radar_zone_switch.h"
#include "safety.h"
#include "startup_axes.h"
#include "usart.h"
#include "vehicle_tuning.h"
#include "zone2_nav_schedule.h"
#if APP_ZONE2_NAV_MOTION_ENABLE
#include "zone2_motion_reference.h"
#endif
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <float.h>
#include <stdio.h>
#include <string.h>
#if APP_ZONE2_MISSION_ENABLE
#include "field_map.h"
#include "screen.h"
#include "source_body_step.h"
#include "station_vision_wait.h"
#include "region_dispatch.h"
#include <string.h>
#endif
#if APP_ZONE2_POSE_TRACE_ENABLE
#include <stddef.h>
#endif

#define ZONE2_RUN_ID 1U
#define ZONE2_START_ID 2U
#define ZONE2_WAIT_READY_MS 15000U
#define ZONE2_POSE_MS 160U
/* User-approved update-loss horizon; new image admission stays 160ms. */
#define STATION_STREAM_LOST_MS 450U
#define ENDPOINT_RECOVERY_MAX_ATTEMPTS 2U
#define ZONE2_DEG_TO_RAD 0.01745329251994329577f
#define ZONE2_SECTION_PROGRESS_MS 2000U
#define ZONE2_NEXT_TURN_CARRY_DEG 2.0f
#define ZONE2_SECTION_PROGRESS_STEP 0.2f
#define ZONE2_SECTION_POSITION_MM 2.5f
#define ZONE2_SECTION_HEADING_DEG (FUSION_MOTION_HEADING_TOLERANCE_DEG+FUSION_MOTION_HEADING_ROUNDOFF_DEG)
#if APP_ZONE2_MISSION_ENABLE
#define STATION_CORRECTION_MAX_RPM 7U
#define STATION_STEP_MM 30.0f
#define STATION_MIN_TRANSLATION_MM 0.25f
#define STATION_STEP_DEG 10.0f
#define SOURCE_YAW_STEP_DEG 20.0f
#define SOURCE_YAW_GAIN_S 3.0f
#define SOURCE_YAW_MAX_DEG_S 20.0f
#define SOURCE_YAW_WHEEL_MAX_RPM 19U
#define STATION_STOP_MM 0.20f
#define STATION_STOP_DEG 0.15f
#define STATION_HWT_READY_DEG 2.0f
#define STAGE3_HWT_READY_DEG 1.5f
#define STATION_SWEEP_RESERVE_MM 10.0f
/* User2026-12-04: graded correction;3s/6steps are notices only. */
#define STATION_COARSE_STEP_MM 120.0f
#define STATION_COARSE_STEP_DEG 20.0f
#define STATION_COARSE_MAX_RPM 30U
#define STATION_FINE_MAX_RPM 7U
#define STATION_CORRECTION_NOTICE_STEPS 6U
#define STATION_CORRECTION_NOTICE_MS 3000U
#define STATION_POSE_XY_DONE_MM 10.0f
#define STATION_CORRECTION_DEGRADE_ALLOW 0
#if STATION_CORRECTION_DEGRADE_ALLOW
#error Invalid or out-of-tolerance vision may not release the arm
#endif
#endif

typedef enum {
    ZONE2_IDLE, ZONE2_WAIT_READY, ZONE2_SCAN, ZONE2_PREPARE,
    ZONE2_ZERO, ZONE2_STOP, ZONE2_SHADOW_DONE, ZONE2_FAILED,
    ZONE2_TRACK, ZONE2_SECTION_ZERO, ZONE2_DONE
#if APP_ZONE2_MISSION_ENABLE
    , ZONE2_QR_WAIT, ZONE2_STATION_WAIT, ZONE2_MISSION_DONE
#endif
} Zone2Phase;

typedef enum {
    ZONE2_FAULT_NONE, ZONE2_FAULT_HEALTH, ZONE2_FAULT_DEADLINE,
    ZONE2_FAULT_PATH, ZONE2_FAULT_BACKEND, ZONE2_FAULT_SOURCE, ZONE2_FAULT_REFERENCE
#if APP_ZONE2_MISSION_ENABLE
    , ZONE2_FAULT_QR, ZONE2_FAULT_STATION
#endif
} Zone2Fault;

static const FusionConfig s_config = {
    .position_budget_mm=5.0f, .heading_budget_deg=1.0f,
    .position_tolerance_mm=5.0f, .max_error_mm=5.0f,
    .stop_speed_mm_s=2.0f, .stop_omega_deg_s=1.5f,
    .acceleration_hint_mm_s2=VEHICLE_V5_ROUTE_ACCEL_MM_S2, .cross_gain_s=1.0f,
    .lateral_cap_mm_s=40.0f, .preview_s=0.05f,
    .wheel_limit_rpm=640.0f, .heading_reserve_rpm=20.0f,
    .speed_state_margin_mm_s=5.0f, .max_age_ms=ZONE2_POSE_MS
};
static const ChassisMotorCommand s_zero[4] = {
    {1U,0U,0U}, {2U,1U,0U}, {3U,0U,0U}, {4U,1U,0U}
};

static volatile uint32_t s_start_request;
static Zone2NavSchedule s_schedule;
#if APP_ZONE2_NAV_MOTION_ENABLE
static Zone2MotionReference s_trajectory;
static FusionMotionVector s_correction, s_proposed;
static uint32_t s_section, s_section_ms, s_generation, s_station_stop;
static uint32_t s_prepared_reference_generation;
static uint8_t s_second_turn_released,s_rolling_turn_tail;
static float s_live_map_heading_deg,s_live_map_yaw_rate_dps,s_odom_map_heading_deg;
static uint32_t s_endpoint_recovery;
volatile uint32_t g_zone2_endpoint_recovery_count,g_zone2_endpoint_recovery_ms;

/* Approved per-endpoint budget; diagnostic reasons: 1 exhausted, 2 schedule,
 * 3 sweep, 4 release, 5 backend status, 6 begin, 7 power epoch. */
volatile uint32_t g_zone2_endpoint_recovery_attempts,g_zone2_endpoint_recovery_reason;
static uint32_t s_recovery_leg=0xffffffffU,s_recovery_section=0xffffffffU;
volatile uint32_t g_station_stream_loss_count,g_station_stream_loss_ms;
typedef struct {
    uint32_t sequence,now_ms,pose_ms,leg,section,session,observed;
    uint32_t zero_ack_ms,stop_ack_ms,wheel_ms[4];
    int32_t wheel_decirpm[4];
    float x_mm,y_mm,hwt_deg,odom_deg,vx_mm_s,vy_mm_s;
    uint32_t end_sequence;
} Zone2StopSnapshot;
volatile Zone2StopSnapshot g_zone2_zero_snapshot,g_zone2_stop_snapshot;
static void stop_snapshot(volatile Zone2StopSnapshot *out,
    const ChassisZone2CanStatus *can,const FusionObservation *pose,uint32_t now,uint32_t observed)
{
    uint32_t i,seq=(out->sequence+2U)&~1U;
    out->sequence=seq|1U;
    out->now_ms=now;out->pose_ms=observed?pose->sample_ms:0U;out->observed=observed;
    out->leg=s_schedule.leg;out->section=s_section;out->session=can->session;
    out->zero_ack_ms=can->zero_ack_ms;out->stop_ack_ms=can->stop_ack_ms;
    for(i=0U;i<4U;i++) {
        out->wheel_ms[i]=can->wheel_ms[i];out->wheel_decirpm[i]=can->wheel_decirpm[i];
    }
    out->x_mm=observed?pose->position.x_mm:0.0f;out->y_mm=observed?pose->position.y_mm:0.0f;
    out->hwt_deg=s_live_map_heading_deg;out->odom_deg=observed?pose->heading_deg:0.0f;
    out->vx_mm_s=observed?pose->vx_mm_s:0.0f;out->vy_mm_s=observed?pose->vy_mm_s:0.0f;
    out->end_sequence=seq;out->sequence=seq;
}

static HeadingHoldController s_zone2_heading_controller;
#if !APP_ZONE2_MISSION_ENABLE
static uint32_t s_prepare_ms;
static uint32_t s_section_progress_started, s_section_progress_ms, s_section_sample_ms;
static float s_section_checkpoint;
#endif
volatile uint32_t g_zone2_completed_legs;
volatile uint32_t g_station_turn_started_ms,g_station_prepare_publish_ms;
volatile float g_station_prepare_publish_remaining_mm;
#else
static FusionState s_reference;
#endif
static uint32_t s_begin_ms, s_session, s_power_epoch, s_primed, s_zone_locked;
static uint32_t s_restart_request;
#if APP_ZONE2_MISSION_ENABLE
static uint8_t s_qr_retried;
volatile uint32_t g_zone2_qr_cross_ms[2];
volatile float g_zone2_qr_cross_y_mm[2],g_zone2_qr_cross_speed_mm_s[2];
#endif
static uint32_t s_startup_axes_started;
volatile uint32_t g_boot_main_init_done=0U,g_boot_app_init_done=0U,g_boot_app_selftests_skipped=0U;
static uint32_t s_boot_last_tx,s_boot_sequence,s_boot_last_sequence,s_boot_beeped;
static uint32_t s_boot_ready_zone,s_boot_zone_epoch;
static char s_boot_rx[48];
static uint32_t s_boot_rx_length;

static uint16_t boot_crc16(const uint8_t *data,uint32_t length)
{
    uint16_t crc=0xffffU;uint32_t i;uint8_t bit;
    for(i=0U;i<length;i++) {
        crc^=(uint16_t)data[i]<<8;
        for(bit=0U;bit<8U;bit++)crc=(uint16_t)((crc&0x8000U)?((crc<<1)^0x1021U):(crc<<1));
    }
    return crc;
}

static void boot_parse_line(void)
{
    char *comma=strrchr(s_boot_rx,',');unsigned long zone,epoch,sequence;unsigned int received_crc;
    uint32_t prefix_length;
    if(!comma)return;
    prefix_length=(uint32_t)(comma-s_boot_rx)+1U;
    if(sscanf(s_boot_rx,"BA1,%lu,%lu,%lu,%4x",&zone,&epoch,&sequence,&received_crc)!=4)return;
    if(zone!=s_boot_ready_zone || epoch!=s_boot_zone_epoch || sequence!=s_boot_last_sequence ||
       received_crc!=boot_crc16((const uint8_t*)s_boot_rx,prefix_length))return;
    g_boot_app_init_done=1U;
}

uint32_t BootReady_IsReady(void) { return g_boot_app_init_done==1U; }

void BootReady_LinkPoll(uint32_t now)
{
    uint8_t byte;char frame[48];int n;uint16_t crc;uint32_t zone=g_radar_zone_selected;
    if(!g_boot_main_init_done || g_boot_app_init_done || !g_safety_ready || g_can_test_result!=1U ||
       !g_radar_zone_ready || zone<1U || zone>2U)return;
    if((uint32_t)(now-s_boot_last_tx)>=250U) {
        s_boot_last_tx=now;s_boot_last_sequence=++s_boot_sequence;
        n=snprintf(frame,sizeof(frame),"BR1,%lu,%lu,%lu,",(unsigned long)zone,
            (unsigned long)s_boot_zone_epoch,(unsigned long)s_boot_last_sequence);
        if(n>0 && (uint32_t)n<sizeof(frame)-7U) {
            crc=boot_crc16((const uint8_t*)frame,(uint32_t)n);
            n+=snprintf(frame+n,sizeof(frame)-(uint32_t)n,"%04X\r\n",crc);
            if(n>0)(void)USART6_VisionSend((const uint8_t*)frame,(uint16_t)n);
        }
    }
    while(USART6_VisionReadByte(&byte)) {
        if(byte=='\r')continue;
        if(byte=='\n') {
            s_boot_rx[s_boot_rx_length]='\0';boot_parse_line();s_boot_rx_length=0U;
            if(g_boot_app_init_done)break;
        } else if(s_boot_rx_length<sizeof(s_boot_rx)-1U)s_boot_rx[s_boot_rx_length++]=(char)byte;
        else s_boot_rx_length=0U;
    }
}

uint32_t BootReady_SharedByte(uint8_t byte,uint32_t now,uint32_t binary_active)
{
    (void)now;
    if(binary_active || g_boot_app_init_done)return 0U;
    if(byte=='\r')return 1U;
    if(byte=='\n') {s_boot_rx[s_boot_rx_length]='\0';boot_parse_line();s_boot_rx_length=0U;return 1U;}
    if(s_boot_rx_length<sizeof(s_boot_rx)-1U)s_boot_rx[s_boot_rx_length++]=(char)byte;
    else s_boot_rx_length=0U;
    return 1U;
}

void BootReady_BeepStep(void)
{
    uint32_t selected=g_radar_zone_ready?g_radar_zone_selected:0U;
    g_boot_main_init_done=1U;
    if(selected!=s_boot_ready_zone) {
        s_boot_ready_zone=selected;s_boot_zone_epoch++;
        if(!s_boot_zone_epoch)s_boot_zone_epoch=1U;
        g_boot_app_init_done=0U;s_boot_beeped=0U;
        s_boot_last_sequence=0U;s_boot_rx_length=0U;
    }
    BootReady_LinkPoll((uint32_t)xTaskGetTickCount());
    if(g_boot_app_init_done && !s_boot_beeped){Buzzer_Start(1U);s_boot_beeped=1U;}
}
volatile Zone2Phase g_zone2_phase;
volatile Zone2Fault g_zone2_fault;
volatile uint32_t g_zone2_reference_fault_line;
volatile uint32_t g_zone2_first_fault_reason,g_zone2_first_fault_ms,g_zone2_first_fault_path_error;
volatile Zone2NavPathResult g_zone2_path_error;
volatile uint32_t g_zone2_reference_status, g_zone2_stop_pose_ms;
/* Legacy section count is diagnostic only; continuous paths own their segmentation. */
volatile uint32_t g_zone2_sections_expected[ZONE2_NAV_LEGS],g_zone2_sections_actual[ZONE2_NAV_LEGS];
volatile uint32_t g_zone2_scan_obstacle_count;

#if APP_ZONE2_MISSION_ENABLE
typedef struct {
    uint32_t start_ms,end_ms;
} MissionInterval;

volatile struct {
    uint32_t key_ms,scan_start_ms,scan_end_ms,return_ms,page1_ms,failure_ms;
    MissionInterval navigation[ZONE2_NAV_LEGS],station[ZONE2_STATION_COUNT];
    uint32_t receipt_ms[ZONE2_STATION_COUNT][12];
    uint32_t picks,places,unverified_storage_actions;
    uint8_t storage_action_state[ZONE2_STATION_COUNT][3U];
} g_zone2_mission_trace;

static struct {
    char task_code[16];
    uint32_t display_pending;
    uint32_t station_result, station_result_ms, page1_pending;
    AppZone2Station station;
    uint8_t receipt_count, slots[3], base_color[4], planned_base_color[4];
} s_mission;
volatile uint32_t g_zone2_task_display_result;
volatile uint32_t g_source_body_step_request,g_source_body_step_state;
volatile uint32_t g_source_body_step_reason,g_source_body_step_session,g_source_align_rejected;
volatile uint32_t g_source_body_step_elapsed_ms,g_source_body_step_submitted;
volatile uint32_t g_source_align_direction,g_source_align_command_seq,g_source_align_chain_active;
volatile float g_source_align_distance_mm,g_source_align_turn_deg;

typedef enum { STATION_BODY_IDLE,STATION_BODY_ZERO,STATION_BODY_TRACK,STATION_BODY_STOP,STATION_BODY_FINAL_ZERO } StationBodyPhase;
static struct {
    StationBodyPhase phase;
    FusionPoint anchor,target;
    float nominal_yaw,target_yaw;
    uint32_t restoring,started_ms,stop_ms,ready_ms,zero_generation;
    uint32_t stream,closing,observed_ms;
    int16_t last_raw[4];
    uint32_t turning; /* Actual rotation requests use the existing sweep check. */
    uint32_t pose_mode; /* 0=hold/legacy, 1=yaw-only, 2=XY-only with heading hold. */
    uint32_t pose_phase,pose_yaw_active,pose_ticket;
    volatile uint32_t source_heading_ready;
    uint32_t source_yaw_correction;
} s_station_body;
static struct {
 uint32_t ticket,vision_run,vision_pose,vision_sequence,observation_ms,translation_epoch;
 uint32_t anchor_sequence,request_ms;FusionPoint aligned;float heading_delta_deg,aligned_yaw,navigation_trim_deg;
} s_station_fixed;
static uint32_t s_station_translation_epoch;
static struct {
    FusionPoint target;
    uint32_t pose, frame, observation_ms;
} s_stack_visual_goal;
volatile uint32_t g_stack_align_vision_loss_count;
static uint32_t s_station_incoming;
volatile uint32_t g_zone2_preparation_ms;
volatile float g_zone2_station_remaining_mm;
volatile uint32_t g_zone2_approach_ms,g_zone2_vision_handoff_ms,g_zone2_vision_handoff_session;
static uint32_t offer_station(uint32_t now,const FusionObservation *pose,uint32_t index,uint32_t early);
static uint32_t approach_service(const FusionObservation *pose,uint32_t now);
typedef struct {
    uint32_t pose,frame,observed_ms,request,direction,pending;
    float amount,right_mm,yaw_deg;
} StationVision;
#define STATION_VISION_XY 8U
#define STATION_VISION_POSE 10U
extern volatile uint32_t g_low_wheel_hold_ready,g_low_wheel_hold_stage,g_low_wheel_hold_request;
/* Diagnostics only, never a new parking/fault gate. 1=context,2=stale,
 * 3=invalid delta,4=subresolution,5=field edge,6=yellow sweep,
 * 7=command geometry,8=backend busy,9=visual acceptance. */
volatile uint32_t g_station_vision_reject_reason,g_station_vision_reject_tick;
volatile uint32_t g_station_vision_wait_mask;
/* MCU time of the last successfully adopted fresh world-coordinate target. */
volatile uint32_t g_station_stream_update_ms;
volatile uint32_t g_station_vision_reject_ticket,g_station_vision_reject_frame;
volatile uint32_t g_station_vision_reject_counts[17];
volatile uint32_t g_station_correction_steps,g_station_correction_elapsed_ms;
volatile uint32_t g_station_correction_started_ms,g_station_correction_first_motion_ms;
volatile uint32_t g_station_correction_tier,g_station_correction_result;
volatile uint32_t g_station_correction_notice_mask; /* bit0:3s, bit1:7th step requested. */
volatile uint32_t g_station_correction_phase,g_station_correction_yaw_active;
volatile float g_station_correction_residual_mm,g_station_correction_residual_deg;
volatile uint32_t g_station_vision_yaw_spread_mdeg,g_station_vision_xy_spread_um;
volatile uint32_t g_station_vision_quality_known,g_station_vision_failure_reason;
volatile uint32_t g_source_heading_capture_count,g_source_heading_capture_ms;
volatile float g_source_measured_heading_deg,g_source_heading_delta_deg,g_source_heading_trim_deg;
/* V5: source-visit repeatability. The first source visit of the run becomes the
 * reference; every later visit must land and leave close to that same pose. */
volatile uint32_t g_v5_source_visit_count,g_v5_source_repeat_ok,g_v5_source_repeat_blocks;
volatile float g_v5_source_ref_x_mm,g_v5_source_ref_y_mm,g_v5_source_ref_yaw_deg;
volatile float g_v5_source_dx_mm,g_v5_source_dy_mm,g_v5_source_dyaw_deg;
/* V5: landing captured at the vision-alignment edge, not at departure. */
volatile uint32_t g_v5_source_land_ms,g_v5_source_land_ok;
volatile float g_v5_source_land_x_mm,g_v5_source_land_y_mm,g_v5_source_land_yaw_deg;
/* V5: landing reference is captured at the first visit's ALIGNMENT, so later
 * landings are compared landing-to-landing (the departure pose is a different
 * stage and is compared separately). */
volatile float g_v5_source_land_ref_x_mm,g_v5_source_land_ref_y_mm,g_v5_source_land_ref_yaw_deg;
static uint8_t s_v5_source_land_ref_valid;
static uint8_t s_v5_source_ref_valid;
volatile float g_station_departure_yaw_error_deg;
volatile uint32_t g_station_departure_restore_starts;
static uint32_t s_station_correction_started;
typedef struct {float distance,angle,reserve,stop_mm,stop_deg;uint16_t rpm;int32_t delta;} StationGrade;
static const StationGrade s_station_grades[3]={
 {STATION_COARSE_STEP_MM,STATION_COARSE_STEP_DEG,30.0f,3.0f,0.5f,STATION_COARSE_MAX_RPM,15},
 {STATION_STEP_MM,8.0f,10.0f,1.0f,0.25f,STATION_FINE_MAX_RPM,10},
 {5.0f,2.0f,10.0f,0.2f,0.15f,7U,4}};
static uint32_t station_graded(void)
{return s_mission.station.kind!=APP_ZONE2_SOURCE && !s_mission.station_result &&
 g_station_correction_result!=2U && g_station_correction_result!=3U;}
static StationGrade station_grade(void)
{return s_station_grades[g_station_correction_tier<3U?g_station_correction_tier:1U];}
volatile float g_station_vision_reject_yaw_deg,g_station_visual_aligned_yaw_deg;
volatile float g_station_visual_heading_delta_deg;
static void station_vision_reject(uint32_t reason,uint32_t frame,float yaw)
{
 g_station_vision_reject_reason=reason;
 g_station_vision_reject_tick=(uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS;
 g_station_vision_reject_ticket=s_mission.station.ticket;
 g_station_vision_reject_frame=frame;g_station_vision_reject_yaw_deg=yaw;
 if(reason<17U)g_station_vision_reject_counts[reason]++;
}
static StationVision s_station_vision;
static uint32_t s_station_vision_last_pose,s_station_vision_last_frame;
volatile uint32_t g_zone2_vision_subresolution_count,g_zone2_vision_at_target_count;
/* First failure in a station-body session. Validity is written last for SWD. */
enum { VISION_START_POSE=1, VISION_START_STOPPED, VISION_START_FRAME_AGE,
       VISION_START_BACKEND, VISION_START_ZERO_SUBMIT };
volatile struct {
    uint32_t reason,tick_ms,ticket,phase,session,observed,vision_ms,vision_age_ms;
    uint32_t vision_pose,vision_frame,vision_request,vision_pending,speed_batches;
    uint32_t can_state,can_result,can_cause,can_ready,can_feedback_ready;
    uint32_t ack_generation,attempt_generation,ack_mask,tx_mask;
    uint32_t zero_confirmed,zero_ack_ms,stop_ack_ms,next_batch_ms;
} g_zone2_vision_first_fault;

static void station_vision_fault(uint32_t reason,const ChassisZone2CanStatus *can,
                                 uint32_t observed,uint32_t now)
{
    taskENTER_CRITICAL();
    if (s_station_body.stream && !g_zone2_vision_first_fault.reason) {
        g_zone2_vision_first_fault.tick_ms=now;
        g_zone2_vision_first_fault.ticket=s_mission.station.ticket;
        g_zone2_vision_first_fault.phase=s_station_body.phase;
        g_zone2_vision_first_fault.session=s_session;
        g_zone2_vision_first_fault.observed=observed;
        g_zone2_vision_first_fault.vision_ms=s_station_body.observed_ms;
        g_zone2_vision_first_fault.vision_age_ms=now-s_station_body.observed_ms;
        g_zone2_vision_first_fault.vision_pose=s_station_vision.pose;
        g_zone2_vision_first_fault.vision_frame=s_station_vision.frame;
        g_zone2_vision_first_fault.vision_request=s_station_vision.request;
        g_zone2_vision_first_fault.vision_pending=s_station_vision.pending;
        g_zone2_vision_first_fault.speed_batches=g_source_body_step_submitted;
        g_zone2_vision_first_fault.can_state=can->state;
        g_zone2_vision_first_fault.can_result=can->result;
        g_zone2_vision_first_fault.can_cause=can->cause;
        g_zone2_vision_first_fault.can_ready=can->ready;
        g_zone2_vision_first_fault.can_feedback_ready=can->feedback_ready;
        g_zone2_vision_first_fault.ack_generation=can->ack_generation;
        g_zone2_vision_first_fault.attempt_generation=can->attempt_generation;
        g_zone2_vision_first_fault.ack_mask=can->ack_mask;
        g_zone2_vision_first_fault.tx_mask=can->tx_complete_mask;
        g_zone2_vision_first_fault.zero_confirmed=can->zero_confirmed;
        g_zone2_vision_first_fault.zero_ack_ms=can->zero_ack_ms;
        g_zone2_vision_first_fault.stop_ack_ms=can->stop_ack_ms;
        g_zone2_vision_first_fault.next_batch_ms=can->next_batch_ms;
        g_zone2_vision_first_fault.reason=reason;
    }
    taskEXIT_CRITICAL();
}

static uint32_t now_ms(void);
static void fail(Zone2Fault reason);
void AppZone2_StationCorrectionObserve(uint32_t ticket)
{
 if(ticket && ticket==s_mission.station.ticket && g_zone2_phase==ZONE2_STATION_WAIT &&
    !s_station_incoming && station_graded() && !s_station_correction_started) {
  /* Includes a missing/invalid first camera reply, not only actual wheel motion. */
  s_station_correction_started=1U;g_station_correction_started_ms=now_ms();
  g_station_correction_result=1U;
 }
}
static uint32_t station_vision_age_ms(void)
{
 return s_mission.station.kind==APP_ZONE2_STORAGE_STACK?
     VEHICLE_STORAGE_STACK_VISION_AGE_MS:ZONE2_POSE_MS;
}

static uint32_t station_vision_spread_valid(uint32_t xy)
{
 return s_mission.station.kind==APP_ZONE2_STORAGE_STACK || xy<=2000U;
}

void AppZone2_StationVisionQuality(uint32_t xy,uint32_t yaw,uint32_t reason,
    uint32_t extended,uint32_t residual_um,int32_t residual_yaw_mdeg)
{
 g_station_vision_xy_spread_um=xy;g_station_vision_yaw_spread_mdeg=yaw;
 g_station_vision_quality_known=extended;g_station_vision_failure_reason=reason;
 if(extended && !reason && station_vision_spread_valid(xy)) {
  g_station_correction_residual_mm=(float)residual_um/1000.0f;
  g_station_correction_residual_deg=(float)residual_yaw_mdeg/1000.0f;
 }
}
static uint32_t station_correction_budget(uint32_t now,uint32_t next_step)
{
 /* User2026-12-04: time/step notices must not abort visual correction.
  * Keep quality/geometry/communication checks and final arm acceptance. */
 if(!station_graded())return g_station_correction_result!=3U;
 if(s_station_correction_started) {
  g_station_correction_elapsed_ms=now-g_station_correction_started_ms;
  if(g_station_correction_elapsed_ms>=STATION_CORRECTION_NOTICE_MS)
   g_station_correction_notice_mask|=1U;
 }
 if(next_step && g_station_correction_steps>=STATION_CORRECTION_NOTICE_STEPS)
  g_station_correction_notice_mask|=2U;
 return 1U;
}

/* A close request means fresh XY is ready; only measured HWT can finish yaw. */
static uint32_t station_hwt_ready(void)
{
    AppMapPose map;AppHeadingSource heading;
    AppOdometry_ReadMap(&map);
    if(!App_HeadingSourceRead(&heading))return 0U;
    const uint32_t now=now_ms();
    return heading.healthy && App_HeadingFrameAge(&heading,now,1U)<ODOM_YAW_MAX_AGE_MS &&
        map.run_id==s_schedule.run_id && map.start_id==s_schedule.start_id &&
        map.state==APP_MAP_TRACKING && map.based && map.pose.valid && !map.pose.local_origin &&
        !map.pose.continuity_lost && !map.pose.reasons && now-map.pose.sample_ms<=ZONE2_POSE_MS &&
        fabsf(remainderf(s_station_body.nominal_yaw-heading.yaw_deg-map.heading_offset_deg,
                         360.0f))<=STAGE3_HWT_READY_DEG;
}

static uint32_t station_vision_stream(uint32_t ticket,uint32_t pose,uint32_t frame,
    uint32_t observed_ms,uint32_t request,uint32_t direction,float amount,float right_mm,float yaw_deg)
{
    uint32_t accepted=0U,now=now_ms();
    taskENTER_CRITICAL();
    if (ticket && ticket==s_mission.station.ticket &&
        (g_zone2_phase==ZONE2_STATION_WAIT && !s_station_incoming) &&
        !s_mission.station_result && pose && frame &&
        ((int32_t)(now-observed_ms)>=0 && now-observed_ms<=station_vision_age_ms()) &&
        (!s_station_body.closing || s_station_body.phase==STATION_BODY_TRACK) &&
        (request==2U || request==STATION_VISION_XY || request==7U ||
         (request==STATION_VISION_POSE && s_mission.station.kind!=APP_ZONE2_SOURCE)) &&
        (pose!=s_station_vision_last_pose || (int32_t)(frame-s_station_vision_last_frame)>0)) {
        const uint32_t idle_close=request==7U && s_station_body.phase==STATION_BODY_IDLE &&
            (s_mission.station.kind==APP_ZONE2_SOURCE?s_station_body.source_heading_ready:
             (s_mission.station.kind==APP_ZONE2_STORAGE_STACK || station_hwt_ready())) &&
            !s_station_incoming && (int32_t)(observed_ms-s_station_body.ready_ms)>0;
        const uint32_t same_pose=pose==s_station_vision_last_pose;
        s_station_vision_last_pose=pose;
        s_station_vision_last_frame=frame;
        if((request==STATION_VISION_XY || request==STATION_VISION_POSE) &&
           hypotf(amount,right_mm)<STATION_MIN_TRANSLATION_MM) {
            g_zone2_vision_subresolution_count++;station_vision_reject(4U,frame,yaw_deg);
            /* Keep queued work only within its original observation pose. */
            if(!same_pose)s_station_vision.pending=0U;
        } else {
            s_station_vision=(StationVision){pose,frame,observed_ms,request,direction,
                !idle_close,amount,right_mm,yaw_deg};
            accepted=idle_close?2U:1U;
        }
    }
    if(!accepted && g_station_vision_reject_frame!=frame)
        station_vision_reject(((int32_t)(now-observed_ms)<0 || now-observed_ms>station_vision_age_ms())?2U:1U,frame,yaw_deg);
    taskEXIT_CRITICAL();
    return accepted;
}

uint32_t SourceBodyStep_StreamPose(uint32_t ticket,uint32_t pose,uint32_t frame,
    uint32_t observed_ms,float right_mm,float forward_mm,float yaw_deg)
{
    if(!(right_mm>=-1000000.0f && right_mm<=1000000.0f &&
         forward_mm>=-1000000.0f && forward_mm<=1000000.0f &&
         yaw_deg>=-180.0f && yaw_deg<=180.0f)) {
        station_vision_reject(3U,frame,yaw_deg);return 0U;
    }
    {
        const uint32_t accepted=station_vision_stream(ticket,pose,frame,observed_ms,
            STATION_VISION_POSE,0U,forward_mm,right_mm,yaw_deg);
        if(accepted && !s_station_correction_started && station_graded()) {
            /* Start at the first valid correction request, before motor queuing. */
            s_station_correction_started=1U;g_station_correction_started_ms=now_ms();
            g_station_correction_result=1U;
        }
        return accepted;
    }
}

uint32_t SourceBodyStep_Stream(uint32_t ticket,uint32_t pose,uint32_t frame,
    uint32_t observed_ms,uint32_t request,uint32_t direction,float amount)
{
    return station_vision_stream(ticket,pose,frame,observed_ms,request,direction,amount,0.0f,0.0f);
}

uint32_t SourceBodyStep_StreamXY(uint32_t ticket,uint32_t pose,uint32_t frame,
    uint32_t observed_ms,float right_mm,float forward_mm,float camera_yaw_deg)
{
    float offset=0.0f;
#if VEHICLE_V5_SOURCE_CAMERA_YAW
    /* v1.3 edge-parallel heading: the Pi reports the body/target edge angle as an
     * absolute bearing. Only a small correction against the surveyed station
     * heading is believable; anything else falls back to the gyro target. */
    if(camera_yaw_deg>=-180.0f && camera_yaw_deg<=360.0f)
        offset=remainderf(camera_yaw_deg-s_station_body.nominal_yaw,360.0f);
    if(!(fabsf(offset)<=VEHICLE_V5_VISION_YAW_CLAMP_DEG)) offset=0.0f;
#else
    (void)camera_yaw_deg;
#endif
    return station_vision_stream(ticket,pose,frame,observed_ms,STATION_VISION_XY,0U,forward_mm,right_mm,offset);
}

static StationVision station_vision_take(void)
{
    StationVision v;
    taskENTER_CRITICAL();
    v=s_station_vision;s_station_vision.pending=0U;
    if(v.pending && s_mission.station.kind!=APP_ZONE2_SOURCE &&
       ((int32_t)(now_ms()-v.observed_ms)<0 || now_ms()-v.observed_ms>station_vision_age_ms())) {
        station_vision_reject(2U,v.frame,v.yaw_deg);v.pending=0U;
    }
    taskEXIT_CRITICAL();
    return v;
}

uint32_t SourceBodyStep_KeepsPower(void)
{
    return s_station_body.phase!=STATION_BODY_IDLE;
}

uint32_t SourceBodyStep_WheelWindow(void)
{
    return s_station_body.phase!=STATION_BODY_IDLE;
}

uint32_t SourceBodyStep_Busy(void)
{
    return SourceBodyStep_WheelWindow();
}

uint32_t SourceBodyStep_SmallDistanceWindow(void)
{
    return SourceBodyStep_WheelWindow();
}

uint32_t SourceBodyStep_FastAlignmentWindow(void)
{
    return SourceBodyStep_WheelWindow();
}
#endif

#if APP_ZONE2_POSE_TRACE_ENABLE
#define ZONE2_TRACE_CAPACITY 2048U
#define ZONE2_TRACE_PERIOD_MS 100U
#define ZONE2_TRACE_MAGIC 0x3154325AU
#define ZONE2_TRACE_CAPTURE 1U
#define ZONE2_TRACE_FROZEN 2U
#define ZONE2_TRACE_DROPPED 1U
#define ZONE2_TRACE_VALID 0x10U
#define ZONE2_TRACE_TERMINAL 0x20U

typedef struct {
    uint32_t elapsed_ms, source_ms;
    int16_t x_decimm, y_decimm, yaw_centideg;
    uint8_t phase, meta;
} Zone2PoseTraceRecord;

typedef struct {
    uint32_t magic, count, state, fault, flags;
    Zone2PoseTraceRecord records[ZONE2_TRACE_CAPACITY];
} Zone2PoseTrace;

typedef char Zone2PoseTraceLayout[
    sizeof(Zone2PoseTraceRecord)==16U && offsetof(Zone2PoseTrace,records)==20U &&
    sizeof(Zone2PoseTrace)==32788U ? 1 : -1];

volatile Zone2PoseTrace g_zone2_pose_trace __attribute__((section(".bss.zone2_pose_trace"),zero_init));

static struct {
    uint32_t source_ms, valid;
    float x_mm, y_mm, heading_deg;
} s_trace_pose;
static uint32_t s_trace_last_ms;

static void trace_capture(uint32_t now,uint32_t terminal)
{
    Zone2PoseTraceRecord record={0};
    uint32_t count=g_zone2_pose_trace.count;
    float x, y, yaw;

    if (!terminal) {
        if (count && now-s_trace_last_ms<ZONE2_TRACE_PERIOD_MS) return;
        /* Reserve the final record for DONE or FAILED. */
        if (count>=ZONE2_TRACE_CAPACITY-1U) {
            g_zone2_pose_trace.flags|=ZONE2_TRACE_DROPPED;
            return;
        }
        s_trace_last_ms=now;
    }
    record.elapsed_ms=now-s_begin_ms;
    record.source_ms=s_trace_pose.source_ms;
    record.phase=(uint8_t)g_zone2_phase;
    record.meta=(uint8_t)(g_zone2_completed_legs&0x0FU);
    if (s_trace_pose.valid && isfinite(s_trace_pose.x_mm) &&
        isfinite(s_trace_pose.y_mm) && isfinite(s_trace_pose.heading_deg)) {
        x=roundf(s_trace_pose.x_mm*10.0f);
        y=roundf(s_trace_pose.y_mm*10.0f);
        yaw=roundf(remainderf(s_trace_pose.heading_deg,360.0f)*100.0f);
        if (x>=-32768.0f && x<=32767.0f && y>=-32768.0f && y<=32767.0f &&
            yaw>=-18000.0f && yaw<=18000.0f) {
            record.x_decimm=(int16_t)x;
            record.y_decimm=(int16_t)y;
            record.yaw_centideg=(int16_t)yaw;
            record.meta|=ZONE2_TRACE_VALID;
        }
    }
    if (terminal) record.meta|=ZONE2_TRACE_TERMINAL;
    g_zone2_pose_trace.records[count]=record;
    g_zone2_pose_trace.count=count+1U;
    if (terminal) {
        g_zone2_pose_trace.fault=(uint32_t)g_zone2_fault;
        g_zone2_pose_trace.state=ZONE2_TRACE_FROZEN;
    }
}
#endif

static uint32_t now_ms(void)
{
    return (uint32_t)xTaskGetTickCount()*portTICK_PERIOD_MS;
}

static uint32_t newer(uint32_t stamp,uint32_t anchor)
{
    return (int32_t)(stamp-anchor)>0;
}


#if APP_ZONE2_MISSION_ENABLE
extern TaskHandle_t g_zone2_display_task;

void AppZone2_OfferTaskCode(const char *code,uint32_t first_ms,uint32_t last_ms)
{
    uint32_t now=now_ms();
    uint32_t queued=0U;
    if (!FieldMap_TaskCodeValid(code) || now-last_ms>VEHICLE_STAGE1_SCAN_FRESH_MS ||
        (int32_t)(last_ms-first_ms)<0) return;
    taskENTER_CRITICAL();
    /* A valid scanner frame is independent of the navigation QR waypoint. */
    if (!s_mission.task_code[0]) {
        memcpy(s_mission.task_code,code,sizeof(s_mission.task_code));
        g_zone2_mission_trace.scan_start_ms=first_ms;
        g_zone2_mission_trace.scan_end_ms=last_ms;
        s_mission.display_pending=2U;
        queued=1U;
    }
    taskEXIT_CRITICAL();
    if (queued && g_zone2_display_task) xTaskNotifyGive(g_zone2_display_task);
}

void AppZone2_DisplayTaskCode(void)
{
    char code[16]={0};
    uint32_t result_pending,picks,places;
    taskENTER_CRITICAL();
    result_pending=s_mission.page1_pending;
    picks=g_zone2_mission_trace.picks;
    places=g_zone2_mission_trace.places;
    if (!result_pending && s_mission.display_pending) {
        memcpy(code,s_mission.task_code,sizeof(code));
        s_mission.display_pending--;
    }
    taskEXIT_CRITICAL();
    if (result_pending) {
        if (Screen_ShowResult(picks,places)==SCREEN_OK) {
            g_zone2_mission_trace.page1_ms=now_ms();
            s_mission.page1_pending=0U;
        }
        return;
    }
    if (!code[0]) return;
    g_zone2_task_display_result=Screen_ShowTaskCode(code);
    if(g_zone2_task_display_result==SCREEN_OK) {
        taskENTER_CRITICAL();
        s_mission.display_pending=0U;
        taskEXIT_CRITICAL();
    }
}

uint32_t AppZone2_CopyTaskCode(char code[16])
{
    uint32_t ready;
    if (!code) return 0U;
    taskENTER_CRITICAL();
    ready=s_mission.task_code[0]!=0;
    if (ready) memcpy(code,s_mission.task_code,sizeof(s_mission.task_code));
    taskEXIT_CRITICAL();
    return ready;
}

uint32_t AppZone2_StationRead(AppZone2Station *station)
{
    uint32_t ready=0U;
    if (!station) return 0U;
    taskENTER_CRITICAL();
    if ((g_zone2_phase==ZONE2_STATION_WAIT || AppZone2_StationApproaching()) &&
        !s_mission.station_result) {
        *station=s_mission.station;
        ready=1U;
    }
    taskEXIT_CRITICAL();
    return ready;
}

uint32_t AppZone2_StationApproaching(void)
{
    return s_station_incoming && s_schedule.phase==ZONE2_SCHEDULE_ACTIVE &&
        (g_zone2_phase==ZONE2_TRACK || g_zone2_phase==ZONE2_SECTION_ZERO ||
#if APP_ZONE2_NAV_MOTION_ENABLE
         /* 正常到站停车仍持有工位票据并继续机构准备；异常停车不延续。 */
         (g_zone2_phase==ZONE2_STOP && s_station_stop) ||
         (g_zone2_phase==ZONE2_ZERO && s_endpoint_recovery) ||
#endif
         g_zone2_phase==ZONE2_STATION_WAIT);
}

uint32_t AppZone2_SourceHeadingReady(void)
{
    return s_mission.station.kind==APP_ZONE2_SOURCE &&
        s_station_body.source_heading_ready;
}

static uint8_t station_receipts(uint8_t kind)
{
    return kind==APP_ZONE2_ROUGH?12U:6U;
}

static uint8_t storage_ring_for_color(uint8_t color)
{
    uint8_t ring;
    for (ring=1U;ring<=3U;ring++) {
#if APP_ZONE2_UNVERIFIED_TRIAL_ENABLE
        if (s_mission.planned_base_color[ring]==color) return ring;
#else
        if (s_mission.base_color[ring]==color) return ring;
#endif
    }
    return 0U;
}

static uint32_t confirm_transfer(uint8_t item,AppZone2Action action,uint8_t color,uint8_t ring)
{
    switch (action) {
    case APP_ZONE2_SOURCE_GRIP:
    case APP_ZONE2_ROUGH_GRIP:
        g_zone2_mission_trace.picks++;
        break;
    case APP_ZONE2_SOURCE_SLOT:
    case APP_ZONE2_ROUGH_SLOT:
        if (s_mission.slots[item]) return 0U;
        s_mission.slots[item]=color;
        break;
    case APP_ZONE2_ROUGH_SLOT_GRIP:
    case APP_ZONE2_STORAGE_SLOT_GRIP:
        if (s_mission.slots[item]!=color) return 0U;
        s_mission.slots[item]=0U;
        break;
    case APP_ZONE2_STORAGE_PLACE:
#if APP_ZONE2_UNVERIFIED_TRIAL_ENABLE
        break;
#else
        if (s_mission.station.kind==APP_ZONE2_STORAGE_BASE) {
            if (s_mission.base_color[ring]) return 0U;
            s_mission.base_color[ring]=color;
        } else if (s_mission.base_color[ring]!=color) return 0U;
        g_zone2_mission_trace.storage_action_state[s_mission.station.leg-2U][item]=
            APP_ZONE2_STATION_VERIFIED;
        /* Fall through to count confirmed field placements. */
#endif
    case APP_ZONE2_ROUGH_PLACE:
        g_zone2_mission_trace.places++;
        break;
    default:
        return 0U;
    }
    return 1U;
}

uint32_t AppZone2_StationConfirm(uint32_t ticket,uint8_t item,AppZone2Action action,
    uint8_t color,uint8_t ring)
{
    static const AppZone2Action source[]={APP_ZONE2_SOURCE_GRIP,APP_ZONE2_SOURCE_SLOT};
    static const AppZone2Action rough[]={APP_ZONE2_ROUGH_SLOT_GRIP,APP_ZONE2_ROUGH_PLACE,
        APP_ZONE2_ROUGH_GRIP,APP_ZONE2_ROUGH_SLOT};
    static const AppZone2Action storage[]={APP_ZONE2_STORAGE_SLOT_GRIP,APP_ZONE2_STORAGE_PLACE};
    const AppZone2Station *station=&s_mission.station;
    const AppZone2Action *expected;
    uint8_t count;
    uint32_t accepted=0U;

    taskENTER_CRITICAL();
    count=s_mission.receipt_count;
    expected=station->kind==APP_ZONE2_SOURCE?source:
        station->kind==APP_ZONE2_ROUGH?rough:storage;
    if (g_zone2_phase==ZONE2_STATION_WAIT && ticket && ticket==station->ticket &&
        !s_mission.station_result && count<station_receipts(station->kind) &&
        item==(count/2U)%3U && action==expected[(count>=6U?2U:0U)+count%2U] &&
        color==station->colors[item] && ring==station->rings[item] &&
        confirm_transfer(item,action,color,ring)) {
        g_zone2_mission_trace.receipt_ms[station->leg-2U][count]=now_ms();
        s_mission.receipt_count++;
        accepted=1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

static void station_commit_alignment(const AppMapPose *map,uint32_t ticket,uint32_t vision_run,
    uint32_t vision_pose,uint32_t vision_sequence,uint32_t observation_ms,uint32_t now)
{
    s_station_fixed.ticket=ticket;
    s_station_fixed.vision_run=vision_run;
    s_station_fixed.vision_pose=vision_pose;
    s_station_fixed.vision_sequence=vision_sequence;
    s_station_fixed.observation_ms=observation_ms;
    s_station_fixed.translation_epoch=s_station_translation_epoch;
    s_station_fixed.aligned=(FusionPoint){map->pose.x_mm,map->pose.y_mm};
    s_station_fixed.aligned_yaw=map->pose.heading_deg;
    s_station_fixed.heading_delta_deg=0.0f;
    g_station_visual_aligned_yaw_deg=map->pose.heading_deg;
    g_station_visual_heading_delta_deg=0.0f;
    g_station_correction_result=2U;
    if(s_station_correction_started)g_station_correction_elapsed_ms=now-g_station_correction_started_ms;
}

uint32_t AppZone2_StationVisualAligned(uint32_t ticket,uint32_t vision_run,
 uint32_t vision_pose,uint32_t vision_sequence,uint32_t observation_ms,
 float error_mm,uint32_t static_valid)
{
 AppMapPose map;uint32_t accepted=0U,now=now_ms();
 if(!station_correction_budget(now,0U))return 0U;
 AppOdometry_ReadMap(&map);
 taskENTER_CRITICAL();
 if(g_zone2_phase==ZONE2_STATION_WAIT && ticket && ticket==s_mission.station.ticket &&
    s_mission.station.kind!=APP_ZONE2_SOURCE && !s_mission.station_result &&
    !s_station_incoming && vision_run && vision_pose && vision_sequence &&
    static_valid==1U && g_station_vision_quality_known &&
    station_vision_spread_valid(g_station_vision_xy_spread_um) &&
    error_mm>=0.0f && error_mm<=(s_mission.station.kind==APP_ZONE2_STORAGE_STACK?
      VEHICLE_STORAGE_STACK_ALIGN_XY_MM:STATION_POSE_XY_DONE_MM) &&
    (int32_t)(now-observation_ms)>=0 && now-observation_ms<=station_vision_age_ms() && (int32_t)(observation_ms-s_station_body.ready_ms)>0 &&
    !SourceBodyStep_Busy() && !g_source_body_step_request && g_low_wheel_hold_ready &&
    map.run_id==s_schedule.run_id && map.start_id==s_schedule.start_id &&
    map.state==APP_MAP_TRACKING && map.based && map.pose.valid && !map.pose.local_origin &&
    !map.pose.continuity_lost && !map.pose.reasons && now-map.pose.sample_ms<=ZONE2_POSE_MS &&
    (s_mission.station.kind==APP_ZONE2_STORAGE_STACK?
      fabsf(g_station_correction_residual_deg)<=VEHICLE_STORAGE_STACK_ALIGN_YAW_MDEG/1000.0f:
      station_hwt_ready())) {
  station_commit_alignment(&map,ticket,vision_run,vision_pose,vision_sequence,observation_ms,now);
  accepted=1U;
 }
 if(!accepted) {
  station_vision_reject((int32_t)(observation_ms-s_station_body.ready_ms)<=0?14U:9U,
    vision_sequence,0.0f);
 }
 taskEXIT_CRITICAL();return accepted;
}
uint32_t AppZone2_StationComplete(uint32_t ticket,uint32_t success)
{
    uint32_t accepted=0U;
    taskENTER_CRITICAL();
    if (g_zone2_phase==ZONE2_STATION_WAIT && ticket && ticket==s_mission.station.ticket &&
        !s_mission.station_result && success<=1U &&
#if APP_ZONE2_UNVERIFIED_TRIAL_ENABLE
        !(success && (s_mission.station.kind==APP_ZONE2_STORAGE_BASE ||
                     s_mission.station.kind==APP_ZONE2_STORAGE_STACK)) &&
#endif
        (!success || (s_mission.receipt_count==station_receipts(s_mission.station.kind) &&
            !SourceBodyStep_Busy() && !g_source_body_step_request))) {
        s_mission.station_result=success?1U:2U;
        s_mission.station_result_ms=now_ms();
        accepted=1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

uint32_t AppZone2_StationCompleteUnverified(uint32_t ticket)
{
    uint32_t accepted=0U;
#if APP_ZONE2_UNVERIFIED_TRIAL_ENABLE
    taskENTER_CRITICAL();
    if (g_zone2_phase==ZONE2_STATION_WAIT && ticket && ticket==s_mission.station.ticket &&
        !s_mission.station_result &&
        (s_mission.station.kind==APP_ZONE2_STORAGE_BASE ||
         s_mission.station.kind==APP_ZONE2_STORAGE_STACK) &&
        s_mission.receipt_count==station_receipts(s_mission.station.kind) &&
        !SourceBodyStep_Busy() && !g_source_body_step_request) {
        uint8_t item;
        for (item=0U;item<3U;item++)
            g_zone2_mission_trace.storage_action_state[s_mission.station.leg-2U][item]=
                APP_ZONE2_STATION_ACTION_COMPLETE_UNVERIFIED;
        g_zone2_mission_trace.unverified_storage_actions+=3U;
        s_mission.station_result=APP_ZONE2_STATION_ACTION_COMPLETE_UNVERIFIED;
        s_mission.station_result_ms=now_ms();
        accepted=1U;
    }
    taskEXIT_CRITICAL();
#else
    (void)ticket;
#endif
    return accepted;
}

static uint32_t scan_has_code(void)
{
    uint32_t ready;
    taskENTER_CRITICAL();
    ready=s_mission.task_code[0]!=0;
    taskEXIT_CRITICAL();
    return ready;
}
#endif

/* First rejected health decision, published valid-last before cancellation.
 * This records the values used for that decision, not a later host snapshot. */
volatile uint32_t g_zone2_health_first[32];
static uint32_t healthy(uint32_t caller)
{
 uint32_t i,mask=0U,raw[5],region[18]={0},parallel=0U;
 taskENTER_CRITICAL();
 raw[0]=g_safety_fault;raw[1]=g_rtos_fault;raw[2]=g_can_ctrl_fault_latched;
 raw[3]=g_can_test_result;raw[4]=g_chassis_auto_cut_vm;
#if APP_ZONE2_MISSION_ENABLE
 parallel=RegionDispatch_HealthSnapshot(region);
#endif
 for(i=0U;i<5U;i++)if(i==3U?raw[i]>1U:raw[i]!=0U)mask|=1UL<<i;
 if(parallel)mask|=32U;
 if(mask && g_zone2_phase!=ZONE2_IDLE && !g_zone2_health_first[0]){
  g_zone2_health_first[1]=now_ms();g_zone2_health_first[2]=caller;
  g_zone2_health_first[3]=g_zone2_phase;g_zone2_health_first[4]=mask;
  for(i=0U;i<5U;i++)g_zone2_health_first[5U+i]=raw[i];
  for(i=0U;i<18U;i++)g_zone2_health_first[10U+i]=region[i];
  g_zone2_health_first[28]=s_session;g_zone2_health_first[29]=s_section;
  g_zone2_health_first[30]=s_station_incoming;
  g_zone2_health_first[31]=g_startup_axes_state;
  g_zone2_health_first[0]=1U;
 }
 taskEXIT_CRITICAL();
 return mask==0U;
}

static void fail_at(Zone2Fault reason,uint32_t reference_line)
{
    taskENTER_CRITICAL();
    if(reference_line && !g_zone2_reference_fault_line)
        g_zone2_reference_fault_line=reference_line;
    if(!g_zone2_first_fault_reason) {
        g_zone2_first_fault_ms=now_ms();
        g_zone2_first_fault_path_error=s_schedule.error;
        g_zone2_first_fault_reason=(uint32_t)reason;
    }
    taskEXIT_CRITICAL();
#if APP_ZONE2_MISSION_ENABLE
    taskENTER_CRITICAL();
    if (s_station_body.phase!=STATION_BODY_IDLE || g_source_body_step_request) {
        g_source_body_step_state=9U;
        g_source_body_step_reason=(uint32_t)reason;
        s_station_body.phase=STATION_BODY_IDLE;
        g_source_body_step_request=0U;
        g_source_align_chain_active=0U;
    }
    (void)RegionDispatch_StopActive();
    g_zone2_mission_trace.failure_ms=now_ms();
    g_zone2_phase=ZONE2_FAILED;
    taskEXIT_CRITICAL();
#endif
    g_zone2_fault=reason;
    g_zone2_path_error=s_schedule.error;
    Zone2NavSchedule_Abort(&s_schedule);
    g_zone2_phase=ZONE2_FAILED;
    if (s_primed) (void)ChassisAuto_Zone2Disarm();
    if (s_zone_locked) RadarZoneSwitch_Unlock();
}

static void fail(Zone2Fault reason)
{
    fail_at(reason,0U);
}

static void reference_fault(uint32_t line)
{
    fail_at(ZONE2_FAULT_REFERENCE,line);
}

/* V5: a terminal phase used to be a dead end. AppZone2_RequestStart only ever
 * accepted ZONE2_IDLE, so every key press after a fault or a finished mission
 * was dropped without a trace and only a power cycle recovered. A press may now
 * re-arm the module when nothing is moving, and every refusal is counted with a
 * reason code so the field can see which gate blocked the start. */
volatile uint32_t g_v5_start_refused,g_v5_start_refuse_reason,g_v5_start_restarted;
extern volatile uint32_t g_low_state,g_it_state,g_source_parallel_state;

static uint32_t zone2_quiescent(void)
{
    if (g_chassis_auto_active) return 0U;
    if (g_low_state==1U || g_it_state==1U || g_it_state==9U || g_source_parallel_state==1U) return 0U;
    if (SourceBodyStep_Busy() || s_station_body.phase!=STATION_BODY_IDLE) return 0U;
    if (!RegionDispatch_Settled()) return 0U;
    if (g_startup_axes_state>=1U && g_startup_axes_state<=4U) return 0U;
    return 1U;
}

/* Zone2-owned state only; fail() already stopped every other owner. */
static void zone2_rearm(void)
{
    RegionDispatch_Reset();
    g_zone2_fault=(Zone2Fault)0;g_zone2_path_error=(Zone2NavPathResult)0;g_zone2_reference_fault_line=0U;
    g_zone2_first_fault_reason=0U;g_zone2_first_fault_ms=0U;g_zone2_first_fault_path_error=0U;
    (void)memset((void*)&g_zone2_health_first,0,sizeof(g_zone2_health_first));
    (void)memset((void*)&g_zone2_mission_trace,0,sizeof(g_zone2_mission_trace));
    (void)memset(&s_mission,0,sizeof(s_mission));
    (void)memset(&s_station_body,0,sizeof(s_station_body));
    (void)memset(&s_station_vision,0,sizeof(s_station_vision));
    (void)memset(&s_station_fixed,0,sizeof(s_station_fixed));
    (void)memset(&s_schedule,0,sizeof(s_schedule));
    (void)memset(&s_trajectory,0,sizeof(s_trajectory));
    (void)memset((void*)g_zone2_sections_expected,0,sizeof(g_zone2_sections_expected));
    (void)memset((void*)g_zone2_sections_actual,0,sizeof(g_zone2_sections_actual));
    g_zone2_pose_trace.state=0U;
    s_mission.receipt_count=0U;
    s_station_vision_last_pose=s_station_vision_last_frame=0U;
    s_prepared_reference_generation=0U;
    s_session=s_power_epoch=s_zone_locked=0U;
    s_start_request=0U;s_restart_request=0U;
    s_station_incoming=s_station_correction_started=0U;
    g_source_body_step_request=g_source_body_step_state=g_source_body_step_session=0U;
    g_source_align_chain_active=0U;
    g_station_correction_result=g_station_correction_steps=g_station_correction_elapsed_ms=0U;
    g_station_correction_started_ms=g_station_correction_first_motion_ms=0U;
    g_station_correction_tier=g_station_correction_notice_mask=0U;
    g_station_correction_phase=g_station_correction_yaw_active=0U;
    g_station_correction_residual_mm=g_station_correction_residual_deg=0.0f;
    /* Re-home from scratch: StartupAxes_Begin only accepts state 0. */
    g_startup_axes_state=0U;g_startup_axes_cause=0U;s_startup_axes_started=0U;
    g_zone2_phase=ZONE2_IDLE;
}

static uint32_t current_map(void)
{
    return Zone2NavSchedule_MapCurrent(&s_schedule);
}

static uint32_t sources(const ChassisZone2CanStatus *can,uint32_t *now,
    AppMapPose *map,AppHeadingSource *heading)
{
    AppOdometry_ReadMap(map);
    if (!App_HeadingSourceRead(heading)) return 0U;
    *now=now_ms();
    return can->run_id==ZONE2_RUN_ID && can->power_epoch && can->feedback_ready &&
        (!s_power_epoch || can->power_epoch==s_power_epoch) &&
        map->run_id==ZONE2_RUN_ID && map->start_id==s_zone_locked &&
        map->map_version==VEHICLE_MAP_VERSION && map->state==APP_MAP_TRACKING &&
        map->based && map->pose.valid && !map->pose.local_origin &&
        !map->pose.continuity_lost && !map->pose.reasons &&
        *now-map->pose.sample_ms<=ZONE2_POSE_MS && heading->healthy &&
        App_HeadingFrameAge(heading,*now,1U)<ODOM_YAW_MAX_AGE_MS &&
        App_HeadingFrameAge(heading,*now,2U)<ODOM_YAW_MAX_AGE_MS &&
        fabsf(heading->rate_dps)<=360.0f;
}

static uint32_t observation(const ChassisZone2CanStatus *can,uint32_t now,
    FusionObservation *o,AppHeadingSource *heading)
{
    AppMapPose map;
    ChassisWheelSpeeds wheels;
    ChassisBodyVelocity body;
    float driver_rpm[4], c, s;
    uint32_t i, source_ready;

    source_ready=sources(can,&now,&map,heading);
#if APP_ZONE2_POSE_TRACE_ENABLE
    s_trace_pose.source_ms=map.pose.sample_ms;
#endif
    if (!source_ready) return 0U;
    for (i=0U;i<4U;i++) driver_rpm[i]=0.1f*(float)can->wheel_decirpm[i];
    if (!Chassis_DriverFeedbackToLogical(driver_rpm,can->position_mask,&wheels) ||
        !Chassis_Forward(&g_chassis_geometry,&wheels,&body)) return 0U;
    c=cosf(map.pose.heading_deg*ZONE2_DEG_TO_RAD);
    s=sinf(map.pose.heading_deg*ZONE2_DEG_TO_RAD);
    *o=(FusionObservation){0};
    if (s_schedule.plan.valid) o->identity=s_schedule.plan.input.identity;
    else o->identity=(FusionIdentity){ZONE2_RUN_ID,s_zone_locked,
        s_schedule.map.context.map_generation,VEHICLE_MAP_VERSION,0U,0U};
    o->position=(FusionPoint){map.pose.x_mm,map.pose.y_mm};
    o->heading_deg=map.pose.heading_deg;
    s_live_map_heading_deg=remainderf(heading->yaw_deg+map.heading_offset_deg,360.0f);
    s_live_map_yaw_rate_dps=heading->rate_dps;
    s_odom_map_heading_deg=map.pose.heading_deg;
    o->vx_mm_s=c*body.vx_mm_s-s*body.vy_mm_s;
    o->vy_mm_s=s*body.vx_mm_s+c*body.vy_mm_s;
    o->omega_deg_s=heading->rate_dps;
    o->sample_ms=map.pose.sample_ms;
    o->now_ms=now;
    o->valid=1U;
    o->feedback_source=FUSION_MEASURED_FEEDBACK;
#if APP_ZONE2_POSE_TRACE_ENABLE
    s_trace_pose.x_mm=o->position.x_mm;
    s_trace_pose.y_mm=o->position.y_mm;
    s_trace_pose.heading_deg=o->heading_deg;
    s_trace_pose.valid=1U;
#endif
    return 1U;
}

static uint32_t measured_quiet(const FusionObservation *pose)
{
    return fabsf(pose->omega_deg_s)<=s_config.stop_omega_deg_s &&
        hypotf(pose->vx_mm_s,pose->vy_mm_s)<=s_config.stop_speed_mm_s;
}

static uint32_t quiet_since(const FusionObservation *pose,const AppHeadingSource *heading,
    uint32_t anchor)
{
    return newer(pose->sample_ms,anchor) && newer(heading->angle_ms,anchor) &&
        newer(heading->rate_ms,anchor) && measured_quiet(pose);
}

#if APP_ZONE2_MISSION_ENABLE
uint32_t AppZone2_StackAlignAfterVisionLoss(uint32_t ticket,uint32_t vision_run,
    uint32_t last_valid_ms,uint32_t report_ms)
{
    ChassisZone2CanStatus can;
    AppMapPose map;
    AppHeadingSource heading;
    uint32_t now;
    ChassisAuto_Zone2Read(&can);
    if(!sources(&can,&now,&map,&heading) || can.state!=CHASSIS_AUTO_IDLE ||
       fabsf(heading.rate_dps)>s_config.stop_omega_deg_s ||
       !report_ms || now-report_ms>VEHICLE_STORAGE_STACK_VISION_AGE_MS)return 0U;
    for(uint32_t i=0U;i<4U;i++){
        if(can.wheel_decirpm[i] || now-can.wheel_ms[i]>ZONE2_POSE_MS)return 0U;
    }
    taskENTER_CRITICAL();
    const uint32_t stopped_ms=s_station_body.ready_ms;
    const uint32_t wait_from=newer(last_valid_ms,stopped_ms)?last_valid_ms:stopped_ms;
    const uint32_t ready=g_zone2_phase==ZONE2_STATION_WAIT &&
        s_mission.station.kind==APP_ZONE2_STORAGE_STACK && !s_station_incoming &&
        ticket && ticket==s_mission.station.ticket && vision_run && !s_mission.station_result &&
        g_station_correction_result==1U && g_station_correction_first_motion_ms &&
        g_source_body_step_state==3U && !SourceBodyStep_Busy() && !g_source_body_step_request &&
        !s_station_vision.pending && g_low_wheel_hold_ready && s_stack_visual_goal.frame &&
        newer(stopped_ms,g_station_correction_first_motion_ms) &&
        newer(map.pose.sample_ms,stopped_ms) && newer(heading.angle_ms,stopped_ms) &&
        newer(heading.rate_ms,stopped_ms) && (int32_t)(now-wait_from)>=(int32_t)STATION_VISION_WAIT_MS &&
        hypotf(map.pose.x_mm-s_stack_visual_goal.target.x_mm,
               map.pose.y_mm-s_stack_visual_goal.target.y_mm)<=VEHICLE_STORAGE_STACK_ALIGN_XY_MM;
    if(ready){
        station_commit_alignment(&map,ticket,vision_run,s_stack_visual_goal.pose,
            s_stack_visual_goal.frame,s_stack_visual_goal.observation_ms,now);
        g_stack_align_vision_loss_count++;
    }
    taskEXIT_CRITICAL();
    return ready;
}
#endif

#if APP_ZONE2_NAV_MOTION_ENABLE
static void start_section(uint32_t batch_ms)
{
    s_section_ms=batch_ms;
    s_second_turn_released=0U;
    s_rolling_turn_tail=0U;
    if(s_endpoint_recovery)s_section_ms-=s_trajectory.sections[s_section].duration_ms;
#if !APP_ZONE2_MISSION_ENABLE
    s_section_progress_started=0U;
#endif
    s_generation=0U;
    s_correction=(FusionMotionVector){0};s_zone2_heading_controller=(HeadingHoldController){0};
    g_zone2_phase=ZONE2_TRACK;
}

static uint32_t turn_heading_in_band(float target_deg,float tolerance_deg)
{
    return fabsf(remainderf(target_deg-s_live_map_heading_deg,360.0f))<=tolerance_deg &&
        fabsf(remainderf(target_deg-s_odom_map_heading_deg,360.0f))<=tolerance_deg;
}

static uint32_t turn_tail_pending(float target_deg)
{
    return !turn_heading_in_band(target_deg,s_config.heading_budget_deg) ||
        fabsf(s_live_map_yaw_rate_dps)>s_config.stop_omega_deg_s;
}

static uint32_t return_terminal_section(void)
{
    return s_schedule.leg+1U==ZONE2_NAV_LEGS && s_trajectory.sections[s_section].terminal;
}

static uint32_t return_pose_inside(const FusionObservation *pose)
{
    const float budget=s_config.position_budget_mm;
    return Zone2NavPath_ReturnComplete(&s_schedule.plan.input,pose->position,pose->heading_deg,
        budget,s_config.heading_budget_deg,1U) &&
        Zone2NavPath_ReturnComplete(&s_schedule.plan.input,pose->position,s_live_map_heading_deg,
        budget,s_config.heading_budget_deg,1U);
}

float AppZone2_MapYawRateLimitDps(void)
{
    float target;
    uint32_t turn;
    if(s_schedule.phase!=ZONE2_SCHEDULE_ACTIVE ||
       (g_zone2_phase!=ZONE2_TRACK && g_zone2_phase!=ZONE2_SECTION_ZERO && g_zone2_phase!=ZONE2_STOP))
        return ODOM_YAW_DEFAULT_RATE_DPS;
    if(s_endpoint_recovery || s_rolling_turn_tail)return 280.0f;
    turn=Zone2MotionReference_TurnTarget(&s_trajectory,s_section,(int32_t)(now_ms()-s_section_ms),&target);
    /* Keep the turn bound through the measured angular coast onto the line. */
    if(turn==1U || (turn==2U && turn_tail_pending(target/ZONE2_DEG_TO_RAD)))return 280.0f;
    return ODOM_YAW_DEFAULT_RATE_DPS;
}


static float section_position_tolerance(void)
{return ZONE2_SECTION_POSITION_MM;}
static uint32_t section_error(const FusionObservation *pose,const FusionMotionVector *endpoint,float *error)
{
    float position=hypotf(pose->position.x_mm-endpoint->x,pose->position.y_mm-endpoint->y);
    float heading=pose->heading_deg-endpoint->yaw/ZONE2_DEG_TO_RAD;
    float yaw;
    if (!(position<=FLT_MAX && heading>=-FLT_MAX && heading<=FLT_MAX)) return 0U;
    yaw=fabsf(remainderf(heading,360.0f));
    *error=fmaxf(position/section_position_tolerance(),yaw/ZONE2_SECTION_HEADING_DEG);
    return 1U;
}

#if !APP_ZONE2_MISSION_ENABLE
static uint32_t section_stalled(const FusionObservation *pose,float error)
{
    if (!s_section_progress_started || newer(pose->sample_ms,s_section_sample_ms)) {
        if (!s_section_progress_started || s_section_checkpoint-error>=ZONE2_SECTION_PROGRESS_STEP) {
            s_section_checkpoint=error;
            s_section_progress_ms=pose->now_ms;
        }
        s_section_sample_ms=pose->sample_ms;
        s_section_progress_started=1U;
    }
    return pose->now_ms-s_section_progress_ms>=ZONE2_SECTION_PROGRESS_MS;
}
#endif

static uint32_t submit_zero(const ChassisZone2CanStatus *can)
{
    uint32_t ok=ChassisAuto_Zone2SubmitAt(ZONE2_RUN_ID,s_session,can->ack_generation+1U,
        can->next_batch_ms,s_zero);
    return ok;
}

static void motion_batch(const ChassisZone2CanStatus *can,const FusionObservation *pose)
{
    FusionMotionFeedbackInput in={0};
    FusionMotionFeedbackBatch out;
    int32_t sample=(int32_t)(pose->sample_ms-s_section_ms);
    int32_t next=(int32_t)(can->next_batch_ms-s_section_ms);
    int32_t end=(int32_t)s_trajectory.sections[s_section].duration_ms;
    float turn_target,previous_turn;
    uint32_t i,turn,return_capture,waiting_first_turn=0U;

    /* A post-STOP retry corrects the completed endpoint only. Never replay
     * the last line/90deg reference ramp when its session is reopened. */
    if(s_endpoint_recovery)sample=next=end;
    if (s_generation) {
        if (can->ack_generation!=s_generation || can->ack_mask!=0x0FU ||
            can->tx_complete_mask!=0x0FU) {
            fail(ZONE2_FAULT_BACKEND);
            return;
        }
#if APP_ZONE2_RADAR_NAV_ENABLE
        if(s_radar_first_motion_pending) {
            if(!RadarObserver_RequestCompetitionStow()){fail(ZONE2_FAULT_PATH);return;}
            s_radar_first_motion_pending=0U;
            s_radar_stow_requested=1U;
        }
#endif
        s_correction=s_proposed;
        s_generation=0U;
    }
    if(!s_endpoint_recovery &&
       Zone2MotionReference_CanRollFromTurn(&s_trajectory,s_section,pose->position,
           s_live_map_heading_deg,s_odom_map_heading_deg,s_live_map_yaw_rate_dps)) {
        s_section++;
        start_section(can->next_batch_ms);
        s_rolling_turn_tail=1U;
        sample=(int32_t)(pose->sample_ms-s_section_ms);
        next=0;
        end=(int32_t)s_trajectory.sections[s_section].duration_ms;
    }
    if (!Zone2MotionReference_Sample(&s_trajectory,s_section,sample,&in.reference)) {
        reference_fault(__LINE__);
        return;
    }
    in.measured=(FusionMotionVector){pose->position.x_mm,pose->position.y_mm,pose->heading_deg*ZONE2_DEG_TO_RAD};
    in.committed=s_correction;
    in.inverse_yaw_rad=s_live_map_heading_deg*ZONE2_DEG_TO_RAD;in.inverse_yaw_enabled=1U;
    turn=Zone2MotionReference_TurnTargets(&s_trajectory,s_section,next,&turn_target,&previous_turn);
    if(turn && turn_target!=previous_turn && !s_second_turn_released) {
        /* Both moving blends and their tails have full turning clearance.
         * Carry a small residual into the second target on schedule. */
        if(turn_tail_pending(previous_turn/ZONE2_DEG_TO_RAD)) {
            waiting_first_turn=1U;
            turn_target=previous_turn;
            turn=1U;
        } else s_second_turn_released=1U;
    }
    if(s_endpoint_recovery) {turn=1U;turn_target=in.reference.yaw;}
    if(s_rolling_turn_tail) {
        const Zone2MotionSpan *line=&s_trajectory.spans[s_trajectory.sections[s_section].first_span];
        const float target=line->data.line.heading_rad;
        if(turn_tail_pending(target/ZONE2_DEG_TO_RAD)) {
            turn_target=target;
            turn=2U;
        } else s_rolling_turn_tail=0U;
    }
    return_capture=return_terminal_section() && sample>=end;
    if(return_capture && !return_pose_inside(pose)) {
        turn=1U;
        turn_target=in.reference.yaw;
    }
    if(turn) {
        in.reference.yaw=turn_target;
        /* Return to the existing line PD once inside its validated heading envelope. */
        if(turn==1U || turn_tail_pending(turn_target/ZONE2_DEG_TO_RAD)) {
            in.direct_yaw_enabled=1U;
            in.direct_yaw_rad_s=FusionMotion_TurnYawRate(turn_target,s_live_map_heading_deg);
            in.direct_measured_yaw_rad=s_live_map_heading_deg*ZONE2_DEG_TO_RAD;
            s_zone2_heading_controller=(HeadingHoldController){0};
        }
    }
    in.reference_complete=!waiting_first_turn && (int32_t)(pose->now_ms-s_section_ms)>=end;
    /* Try the rolling exit first. An already quiet turn can also finish
     * through the ordinary zero-ack handoff if the rolling gate stayed closed. */
    if(s_trajectory.sections[s_section].rolling_turn_exit &&
       (!measured_quiet(pose) || !turn_heading_in_band(in.reference.yaw/ZONE2_DEG_TO_RAD,
            ZONE2_SECTION_HEADING_DEG))) in.reference_complete=0U;
    in.capture_complete=sample>=end;
    if(s_endpoint_recovery)in.reference_complete=in.capture_complete=1U;
#if APP_ZONE2_MISSION_ENABLE
    if(!in.capture_complete && sample>=end/2 &&
       (!s_trajectory.sections[s_section].rolling_turn_exit || measured_quiet(pose)) &&
       s_trajectory.sections[s_section].span_count==1U &&
       s_trajectory.spans[s_trajectory.sections[s_section].first_span].kind==2U) {
        FusionMotionVector endpoint;
        float error;
        if(Zone2MotionReference_Sample(&s_trajectory,s_section,end,&endpoint) &&
           section_error(pose,&endpoint,&error) && error<=1.0f &&
           fabsf(remainderf(endpoint.yaw/ZONE2_DEG_TO_RAD-s_live_map_heading_deg,360.0f))
                <=ZONE2_SECTION_HEADING_DEG) {
            in.reference=endpoint;
            in.reference_complete=in.capture_complete=1U;
        }
    }
#endif
    if(return_terminal_section() && in.reference_complete &&
       (!return_pose_inside(pose) || !measured_quiet(pose)))
        in.reference_complete=0U;
    for (i=0U;i<CHASSIS_WHEEL_COUNT;i++) {
        FusionMotionVector from,to;
        int32_t slot=next+(int32_t)i*20;
        if (!Zone2MotionReference_Sample(&s_trajectory,s_section,slot,&from) ||
            !Zone2MotionReference_Sample(&s_trajectory,s_section,slot+80,&to)) {
            reference_fault(__LINE__);
            return;
        }
        in.slot_from[i]=(FusionMotionPoint){from.x,from.y};
        in.slot_to[i]=(FusionMotionPoint){to.x,to.y};
        in.slot_yaw_delta[i]=0.0f;
    }
    if(!in.direct_yaw_enabled) {
        float angle=in.reference.yaw; /* Entry prefix can hold a different heading. */
        float target_deg=remainderf(angle/ZONE2_DEG_TO_RAD,360.0f);
        float dx=(in.slot_to[0].x-in.slot_from[0].x)/0.08f;
        float dy=(in.slot_to[0].y-in.slot_from[0].y)/0.08f;
        float body_forward=dx*cosf(angle)+dy*sinf(angle);
        float body_lateral=-dx*sinf(angle)+dy*cosf(angle);
        float kp,kd,correction,error;
        if(fabsf(remainderf(target_deg-pose->heading_deg,360.0f))<=10.0f) {
            if(fabsf(body_forward)>1.0f && fabsf(body_lateral)>1.0f) {
                float longitudinal_kp=(body_forward>=0.0f)?APP_SPEED_TRIAL160_FORWARD_HEADING_KP_RPM_PER_DEG:APP_SPEED_TRIAL160_HEADING_KP_RPM_PER_DEG;
                float longitudinal_kd=(body_forward>=0.0f)?APP_SPEED_TRIAL160_FORWARD_HEADING_KD_RPM_PER_DPS:APP_SPEED_TRIAL160_HEADING_KD_RPM_PER_DPS;
                float lateral_kp=(body_lateral>=0.0f)?APP_SPEED_TRIAL160_LEFT_HEADING_KP_RPM_PER_DEG:APP_SPEED_TRIAL160_RIGHT_HEADING_KP_RPM_PER_DEG;
                float lateral_kd=(body_lateral>=0.0f)?APP_SPEED_TRIAL160_LEFT_HEADING_KD_RPM_PER_DPS:APP_SPEED_TRIAL160_RIGHT_HEADING_KD_RPM_PER_DPS;
                kp=fmaxf(longitudinal_kp,lateral_kp);kd=fmaxf(longitudinal_kd,lateral_kd);
            } else if(fabsf(body_forward)>=fabsf(body_lateral)) {
                kp=(body_forward>=0.0f)?APP_SPEED_TRIAL160_FORWARD_HEADING_KP_RPM_PER_DEG:APP_SPEED_TRIAL160_HEADING_KP_RPM_PER_DEG;
                kd=(body_forward>=0.0f)?APP_SPEED_TRIAL160_FORWARD_HEADING_KD_RPM_PER_DPS:APP_SPEED_TRIAL160_HEADING_KD_RPM_PER_DPS;
            } else {
                kp=(body_lateral>=0.0f)?APP_SPEED_TRIAL160_LEFT_HEADING_KP_RPM_PER_DEG:APP_SPEED_TRIAL160_RIGHT_HEADING_KP_RPM_PER_DEG;
                kd=(body_lateral>=0.0f)?APP_SPEED_TRIAL160_LEFT_HEADING_KD_RPM_PER_DPS:APP_SPEED_TRIAL160_RIGHT_HEADING_KD_RPM_PER_DPS;
            }
            if(HeadingController_HoldStepRoute(&s_zone2_heading_controller,
                target_deg,s_live_map_heading_deg,
                s_live_map_yaw_rate_dps,pose->now_ms,kp,kd,(float)APP_SPEED_TRIAL160_HEADING_MAX_RPM,
                &correction,&error)==1U) {
                in.heading_correction_rpm=correction;
                in.heading_pd_enabled=1U;
            }
        }
    }

    in.prioritize_field_y=s_schedule.leg==5U && s_section==1U &&
        !turn && !in.reference_complete && FusionReference_SourceDirect(&s_schedule.plan.input);
    if (!FusionMotion_FeedbackBatch(&in,&out)) {
        reference_fault(__LINE__);
        return;
    }
    if (!ChassisAuto_Zone2SubmitAt(ZONE2_RUN_ID,s_session,can->ack_generation+1U,
        can->next_batch_ms,out.commands)) {
        fail(ZONE2_FAULT_BACKEND);
        return;
    }
#if APP_ZONE2_RADAR_NAV_ENABLE
    if(!s_radar_stow_requested) {
        for(i=0U;i<CHASSIS_WHEEL_COUNT;i++)if(out.commands[i].speed_raw) {
            s_radar_first_motion_pending=1U;
            break;
        }
    }
#endif
#if APP_ZONE2_MISSION_ENABLE
    if((s_schedule.leg==2U || s_schedule.leg==5U) && !g_region_source_departure_first_batch_ms) {
        for(i=0U;i<4U;i++)if(out.commands[i].speed_raw) {
            g_region_source_departure_batch_due_ms=can->next_batch_ms;
            g_region_source_departure_first_batch_ms=now_ms();
            break;
        }
    }
#endif
    s_generation=can->ack_generation+1U;
    s_proposed=out.correction;
    g_zone2_reference_status=FUSION_FOLLOW;
    if (out.finish_requested) {
        stop_snapshot(&g_zone2_zero_snapshot,can,pose,now_ms(),1U);
        g_zone2_phase=ZONE2_SECTION_ZERO;
    }
}

static void finish_navigation(void)
{
    (void)ChassisAuto_Zone2Disarm();
    s_primed=0U;
    RadarZoneSwitch_Unlock();
    s_zone_locked=0U;
#if APP_ZONE2_MISSION_ENABLE
    g_zone2_mission_trace.return_ms=now_ms();
    taskENTER_CRITICAL();
    s_mission.page1_pending=1U;
    g_zone2_phase=ZONE2_MISSION_DONE;
    taskEXIT_CRITICAL();
#else
    g_zone2_phase=ZONE2_DONE;
#endif
    g_zone2_reference_status=FUSION_DONE;
}

#if APP_ZONE2_MISSION_ENABLE
static void observe_qr_edge(const FusionObservation *pose)
{
    FusionPoint before;
    float qr_y,scan_tolerance,in_x,in_y;
    if(!s_schedule.route.qr_edge || s_schedule.phase!=ZONE2_SCHEDULE_ACTIVE ||
       (g_zone2_phase!=ZONE2_TRACK && g_zone2_phase!=ZONE2_SECTION_ZERO))return;
    taskENTER_CRITICAL();
    before=s_schedule.route.reference.points[s_schedule.route.qr_edge-1U];
    qr_y=s_schedule.route.reference.points[s_schedule.route.qr_edge].y_mm;
    in_x=FIELD_SCAN_X_MM-before.x_mm;
    in_y=qr_y-before.y_mm;
    scan_tolerance=(s_schedule.route.qr_stop || before.y_mm==qr_y || qr_y==FIELD_SCAN_Y_MM)
        ?ZONE2_SECTION_POSITION_MM:0.0f;
    if(pose->position.y_mm>=qr_y-scan_tolerance &&
       pose->position.y_mm<FIELD_GRID_SIZE_MM &&
       fabsf(pose->position.x_mm-FIELD_SCAN_X_MM)<0.5f*FIELD_GRID_SIZE_MM &&
       fabsf(remainderf(s_live_map_heading_deg-90.0f,360.0f))<=2.0f) {
        if(!g_zone2_qr_cross_ms[s_qr_retried] &&
           (pose->position.x_mm-FIELD_SCAN_X_MM)*in_x+(pose->position.y_mm-qr_y)*in_y>=
               -ZONE2_SECTION_POSITION_MM*hypotf(in_x,in_y)) {
            g_zone2_qr_cross_y_mm[s_qr_retried]=pose->position.y_mm;
            g_zone2_qr_cross_speed_mm_s[s_qr_retried]=hypotf(pose->vx_mm_s,pose->vy_mm_s);
            g_zone2_qr_cross_ms[s_qr_retried]=pose->sample_ms;
        }
    }
    taskEXIT_CRITICAL();
}
static void release_to_prepare(const ChassisZone2CanStatus *can)
{
    if (!ChassisAuto_Zone2ReleaseCompleted(ZONE2_RUN_ID,can->session))
        fail(ZONE2_FAULT_BACKEND);
    else
        g_zone2_phase=ZONE2_PREPARE;
}
static void wait_at_scan(ChassisZone2CanStatus *can,const FusionObservation *pose,
    const AppHeadingSource *heading,uint32_t observed,uint32_t now)
{
    if (!scan_has_code()) return;
    if (!observed || !can->wheel_quiet || !quiet_since(pose,heading,can->stop_ack_ms)) {
        fail(ZONE2_FAULT_SOURCE);
        return;
    }
    if (!ChassisAuto_Zone2ReleaseCompleted(ZONE2_RUN_ID,can->session)) {
        fail(ZONE2_FAULT_BACKEND);
        return;
    }
    (void)now;
    g_zone2_phase=ZONE2_PREPARE;
}

/* Exact rectangular support over the current-to-held heading interval. */
static float station_translation_support(float lo,float hi,float a,float b)
{
    float peak=fmaxf(a*fabsf(cosf(lo))+b*fabsf(sinf(lo)),
                     a*fabsf(cosf(hi))+b*fabsf(sinf(hi)));
    const float angle=atan2f(b,a);
    int32_t k;
    for(k=-2;k<=2;k++) {
        const float base=(float)k*180.0f*ZONE2_DEG_TO_RAD;
        if((lo<=base+angle && hi>=base+angle) ||
           (lo<=base-angle && hi>=base-angle)) return hypotf(a,b);
    }
    return peak;
}
/* Continuous swept-rectangle refinement for a broad AABB overlap.
 * Eight endpoint corners enclose each chord; arc sagitta plus the existing
 * heading uncertainty bounds the whole continuous sweep. Existing10+5mm
 * tracking/position reserves remain. No body size or obstacle is reduced. */
static uint32_t station_axis_separates(const FusionPoint points[8],const FusionBox *box,
    float nx,float ny,float margin)
{
    float lo,hi,v,c,r;uint32_t i;
    if(fabsf(nx)+fabsf(ny)<1.0e-6f)return 0U;
    lo=hi=points[0].x_mm*nx+points[0].y_mm*ny;
    for(i=1U;i<8U;i++){
        v=points[i].x_mm*nx+points[i].y_mm*ny;
        lo=fminf(lo,v);hi=fmaxf(hi,v);
    }
    c=0.5f*(box->min_x+box->max_x)*nx+0.5f*(box->min_y+box->max_y)*ny;
    r=(0.5f*(box->max_x-box->min_x)+margin)*fabsf(nx)+
      (0.5f*(box->max_y-box->min_y)+margin)*fabsf(ny);
    return hi<c-r || lo>c+r;
}
static uint32_t station_sweep_box_clear(FusionPoint from,FusionPoint target,
    float from_yaw,float target_yaw,const FusionBox *box,float travel_reserve_mm)
{
    FusionPoint points[8];
    const float length=VEHICLE_BODY_LENGTH_MM*0.5f,width=VEHICLE_BODY_WIDTH_MM*0.5f;
    const float radius=hypotf(length,width);
    const float angle=remainderf(target_yaw-from_yaw,360.0f);
    const float distance=hypotf(target.x_mm-from.x_mm,target.y_mm-from.y_mm);
    const uint32_t slices=(uint32_t)fmaxf(1.0f,ceilf(fmaxf(fabsf(angle)/5.0f,distance/5.0f)));
    const float margin=travel_reserve_mm+s_config.position_budget_mm+
        radius*(1.0f-cosf(0.5f*angle/(float)slices*ZONE2_DEG_TO_RAD))+
        2.0f*radius*sinf(0.5f*s_config.heading_budget_deg*ZONE2_DEG_TO_RAD)+0.01f;
    uint32_t slice,end,i,j,separated;
    for(slice=0U;slice<slices;slice++){
        for(end=0U;end<2U;end++){
            const float u=(float)(slice+end)/(float)slices;
            const float yaw=(from_yaw+angle*u)*ZONE2_DEG_TO_RAD;
            const float c=cosf(yaw),s=sinf(yaw);
            const float x=from.x_mm+(target.x_mm-from.x_mm)*u;
            const float y=from.y_mm+(target.y_mm-from.y_mm)*u;
            for(i=0U;i<4U;i++){
                const float a=(i&1U)?length:-length;
                const float b=(i&2U)?width:-width;
                points[end*4U+i]=(FusionPoint){x+a*c-b*s,y+a*s+b*c};
            }
        }
        separated=station_axis_separates(points,box,1.0f,0.0f,margin) ||
                  station_axis_separates(points,box,0.0f,1.0f,margin);
        /* All pairs include every edge normal of the convex hull of the
         * endpoint rectangles; no explicit hull allocation is needed. */
        for(i=0U;i<8U && !separated;i++)for(j=i+1U;j<8U && !separated;j++)
            separated=station_axis_separates(points,box,
                points[i].y_mm-points[j].y_mm,points[j].x_mm-points[i].x_mm,margin);
        if(!separated)return 0U;
    }
    return 1U;
}
static float station_xy_sweep_reserve(float reserve)
{
    /* Use the existing fine-step reserve for stack XY, including its first step. */
    if(s_mission.station.kind==APP_ZONE2_STORAGE_STACK && s_station_body.pose_mode==2U)
        return fminf(reserve,STATION_SWEEP_RESERVE_MM);
    return reserve;
}

static uint32_t station_step_clear_with_reserve(FusionPoint from,FusionPoint target,
    float from_yaw,float target_yaw,float travel_reserve_mm,uint32_t report_rejection)
{
    static const FusionBox yellow[]={{550,550,1000,1000},{550,1400,1000,1850},
        {1400,550,1850,1000},{1400,1400,1850,1850}};
    const float h=remainderf(from_yaw,360.0f);
    const float end=h+remainderf(target_yaw-from_yaw,360.0f);
    const float lo=(fminf(h,end)-s_config.heading_budget_deg)*ZONE2_DEG_TO_RAD;
    const float hi=(fmaxf(h,end)+s_config.heading_budget_deg)*ZONE2_DEG_TO_RAD;
    const float reserve=travel_reserve_mm+s_config.position_budget_mm;
    const float l=VEHICLE_BODY_LENGTH_MM*0.5f,w=VEHICLE_BODY_WIDTH_MM*0.5f;
    const float ex=station_translation_support(lo,hi,l,w)+reserve;
    const float ey=station_translation_support(lo,hi,w,l)+reserve;
    FusionBox hull;
    uint32_t i;
    /* Cover the complete requested heading interval, including its extrema.
     * Small turns do not sweep a full revolution. Full 90-degree turns still
     * include all rectangular support maxima and the existing error reserve. */
    hull=(FusionBox){fminf(from.x_mm,target.x_mm)-ex,fminf(from.y_mm,target.y_mm)-ey,
        fmaxf(from.x_mm,target.x_mm)+ex,fmaxf(from.y_mm,target.y_mm)+ey};
    const float min_x=return_terminal_section() &&
        FusionReference_Return2Corridor(&s_schedule.plan.input,from) &&
        FusionReference_Return2Corridor(&s_schedule.plan.input,target)?FIELD_RETURN2_SWEEP_MIN_X_MM:0.0f;
    if (!(hull.min_x>min_x && hull.min_y>0.0f &&
          hull.max_x<FIELD_SIZE_MM && hull.max_y<FIELD_SIZE_MM)) {
        if(report_rejection)station_vision_reject(5U,s_station_vision.frame,target_yaw-from_yaw);
        return 0U;
    }
    /* Field-test exception for second-storage visual XY only. */
    if(g_zone2_phase==ZONE2_STATION_WAIT && s_mission.station.kind==APP_ZONE2_STORAGE_STACK &&
       s_station_body.pose_mode==2U)return 1U;
    for (i=0U;i<sizeof(yellow)/sizeof(yellow[0]);i++) {
        if (hull.min_x<=yellow[i].max_x && hull.max_x>=yellow[i].min_x &&
            hull.min_y<=yellow[i].max_y && hull.max_y>=yellow[i].min_y &&
            !station_sweep_box_clear(from,target,from_yaw,target_yaw,&yellow[i],travel_reserve_mm)) {
            if(report_rejection)station_vision_reject(6U,s_station_vision.frame,target_yaw-from_yaw);
            return 0U;
        }
    }
    return 1U;
}

static uint32_t station_step_clear(FusionPoint from,FusionPoint target,
    float from_yaw,float target_yaw,uint32_t turning)
{
    (void)turning;
    const float reserve=station_xy_sweep_reserve(station_graded()?station_grade().reserve:STATION_SWEEP_RESERVE_MM);
    const uint32_t clear=station_step_clear_with_reserve(from,target,from_yaw,target_yaw,reserve,1U);
    if(!clear && station_graded() && g_station_correction_tier==0U)
        station_vision_reject(13U,s_station_vision.frame,target_yaw-from_yaw);
    return clear;
}

static uint32_t station_step_target(const FusionObservation *pose,uint32_t request,
    uint32_t direction,float amount,float turn_step_deg)
{
    static const float offset[]={0.0f,90.0f,-90.0f,180.0f};
    float angle;
    const float step_mm=station_graded()?station_grade().distance:STATION_STEP_MM;
    if(station_graded())turn_step_deg=station_grade().angle;
    s_station_body.pose_mode=0U;
    s_station_body.target=pose->position;
    s_station_body.target_yaw=pose->heading_deg;
    if (request==2U) {
        if (direction>3U || !(amount>=STATION_MIN_TRANSLATION_MM && amount<=step_mm)) return 0U;
        angle=(pose->heading_deg+offset[direction])*ZONE2_DEG_TO_RAD;
        s_station_body.target.x_mm+=amount*cosf(angle);
        s_station_body.target.y_mm+=amount*sinf(angle);
    } else if (request==3U) {
        if (!(fabsf(amount)>STATION_STOP_DEG && fabsf(amount)<=turn_step_deg+0.5f)) return 0U;
        s_station_body.target_yaw+=amount;
    } else return 0U;
    s_station_body.turning=(request==3U);
    /* Alignment is a chain of explicit bounded requests, each from its fresh measured pose. */
    if (!(hypotf(s_station_body.target.x_mm-pose->position.x_mm,
                 s_station_body.target.y_mm-pose->position.y_mm)<=step_mm+0.01f) ||
        !(fabsf(remainderf(s_station_body.target_yaw-pose->heading_deg,360.0f))<=turn_step_deg+0.5f))
        return 0U;
    return station_step_clear(pose->position,s_station_body.target,
            pose->heading_deg,s_station_body.target_yaw,s_station_body.turning);
}

static uint32_t station_hwt_target(const FusionObservation *pose)
{
    const float heading_deg=s_mission.station.kind==APP_ZONE2_SOURCE?
        pose->heading_deg:s_live_map_heading_deg;
    const float error=remainderf(s_station_body.nominal_yaw-heading_deg,360.0f);
    const float turn=fmaxf(-SOURCE_YAW_STEP_DEG,fminf(SOURCE_YAW_STEP_DEG,error));
    if(!(fabsf(error)>(s_mission.station.kind==APP_ZONE2_SOURCE?
        STATION_HWT_READY_DEG:STAGE3_HWT_READY_DEG) && fabsf(error)<=180.0f))return 0U;
    s_station_body.target=pose->position;
    s_station_body.target_yaw=remainderf(heading_deg+turn,360.0f);
    s_station_body.pose_mode=1U;s_station_body.turning=1U;
    g_station_correction_phase=1U;g_station_correction_yaw_active=1U;
    return station_step_clear(pose->position,pose->position,pose->heading_deg,s_station_body.target_yaw,1U);
}

/* Bounded same-map pose history for delayed visual frames; no synthetic health. */
typedef struct {uint32_t stamp;FusionPoint point;float yaw;} StationPoseSample;
static StationPoseSample s_station_pose_history[16];
static uint32_t s_station_pose_count,s_station_pose_head;
static void station_pose_remember(const FusionObservation *pose)
{
    StationPoseSample *last;
    if(!pose || !pose->valid || !pose->sample_ms)return;
    if(s_station_pose_count) {
        last=&s_station_pose_history[(s_station_pose_head+15U)%16U];
        if((int32_t)(pose->sample_ms-last->stamp)<=0)return;
    }
    s_station_pose_history[s_station_pose_head]=(StationPoseSample){pose->sample_ms,pose->position,pose->heading_deg};
    s_station_pose_head=(s_station_pose_head+1U)%16U;
    if(s_station_pose_count<16U)s_station_pose_count++;
}
static uint32_t station_pose_at(uint32_t stamp,FusionObservation *pose)
{
    uint32_t i;const StationPoseSample *before=0,*after=0;
    for(i=0U;i<s_station_pose_count;i++) {
        const StationPoseSample *sample=&s_station_pose_history[i];
        if((int32_t)(stamp-sample->stamp)>=0 && (!before || (int32_t)(sample->stamp-before->stamp)>0))before=sample;
        if((int32_t)(sample->stamp-stamp)>=0 && (!after || (int32_t)(sample->stamp-after->stamp)<0))after=sample;
    }
    if(before && !after && stamp-before->stamp<=ZONE2_POSE_MS) {
        /* Bounded extrapolation to a newer image using genuine wheel/HWT velocity. */
        const float dt=(float)(stamp-before->stamp)*.001f;
        pose->position=(FusionPoint){before->point.x_mm+pose->vx_mm_s*dt,before->point.y_mm+pose->vy_mm_s*dt};
        pose->heading_deg=remainderf(before->yaw+pose->omega_deg_s*dt,360.0f);
        return 1U;
    }
    if(!before || !after || after->stamp-before->stamp>ZONE2_POSE_MS)return 0U;
    {
        const float t=after->stamp==before->stamp?0.0f:(float)(stamp-before->stamp)/(float)(after->stamp-before->stamp);
        pose->position=(FusionPoint){before->point.x_mm+t*(after->point.x_mm-before->point.x_mm),
                                    before->point.y_mm+t*(after->point.y_mm-before->point.y_mm)};
        pose->heading_deg=remainderf(before->yaw+t*remainderf(after->yaw-before->yaw,360.0f),360.0f);
    }
    return 1U;
}

static uint32_t station_vision_target(const FusionObservation *pose,const StationVision *v)
{
    float distance,limit,heading,c,s,forward,right;
    FusionObservation image_pose=*pose;
    if(s_mission.station.kind!=APP_ZONE2_SOURCE && s_station_body.phase==STATION_BODY_TRACK &&
       !station_pose_at(v->observed_ms,&image_pose))return 0U;
    if(v->request!=STATION_VISION_XY && v->request!=STATION_VISION_POSE)
        return station_step_target(pose,v->request,v->direction,v->amount,STATION_STEP_DEG);
    distance=hypotf(v->amount,v->right_mm);
    if(!(distance>0.0f)) {
        station_vision_reject(3U,v->frame,v->yaw_deg);return 0U;
    }
    if(station_graded() && s_station_body.phase==STATION_BODY_IDLE)g_station_correction_tier=g_station_correction_steps==0U?0U:
        (distance<=STATION_POSE_XY_DONE_MM?2U:1U);
    limit=(station_graded()||VEHICLE_V5_STATION_CORRECTION_GRADED)?station_grade().distance:STATION_STEP_MM;
    forward=v->amount*fminf(1.0f,limit/distance);
    right=v->right_mm*fminf(1.0f,limit/distance);
    heading=image_pose.heading_deg*ZONE2_DEG_TO_RAD;c=cosf(heading);s=sinf(heading);
    s_station_body.target=(FusionPoint){image_pose.position.x_mm+forward*c+right*s,
        image_pose.position.y_mm+forward*s-right*c};
    /* V5: the source settles VEHICLE_V5_SOURCE_X_BIAS_MM further toward +X (the
     * shelf). Applied to every frame of the same correction, not a separate move. */
    if(s_mission.station.kind==APP_ZONE2_SOURCE)
        s_station_body.target.x_mm+=VEHICLE_V5_SOURCE_X_BIAS_MM;
    const float heading_deg=s_mission.station.kind==APP_ZONE2_SOURCE?
        pose->heading_deg:s_live_map_heading_deg;
    const float yaw_error=s_mission.station.kind==APP_ZONE2_STORAGE_STACK?0.0f:
        remainderf(s_station_body.nominal_yaw-heading_deg,360.0f);
    s_station_body.target_yaw=remainderf(heading_deg+
        fmaxf(-SOURCE_YAW_STEP_DEG,fminf(SOURCE_YAW_STEP_DEG,yaw_error)),360.0f);
    s_station_body.pose_mode=2U;
    if(s_mission.station.kind==APP_ZONE2_STORAGE_STACK) {
        /* Keep the measured full target even if this motion step is clipped. */
        s_stack_visual_goal.target=(FusionPoint){
            image_pose.position.x_mm+v->amount*c+v->right_mm*s,
            image_pose.position.y_mm+v->amount*s-v->right_mm*c};
        s_stack_visual_goal.pose=v->pose;
        s_stack_visual_goal.frame=v->frame;
        s_stack_visual_goal.observation_ms=v->observed_ms;
    }
    s_station_body.turning=0U;s_station_body.pose_phase=0U;s_station_body.pose_yaw_active=0U;
    g_station_correction_phase=0U;g_station_correction_yaw_active=0U;
    if(s_mission.station.kind==APP_ZONE2_STORAGE_BASE ||
       s_mission.station.kind==APP_ZONE2_STORAGE_STACK) {
        const StationGrade grade=station_grade();
        const uint32_t graded=station_graded();
        const float reserve=station_xy_sweep_reserve(graded?grade.reserve:STATION_SWEEP_RESERVE_MM);
        const FusionPoint from=pose->position, target=s_station_body.target;
        const float yaw=s_station_body.target_yaw;
        const FusionPoint delta={target.x_mm-from.x_mm,target.y_mm-from.y_mm};
        if(station_step_clear_with_reserve(from,target,pose->heading_deg,yaw,reserve,0U))
            return 1U;

        /* Test shorter goals in the same direction, using the live start pose.
         * Keep the farthest tested clear endpoint and reobserve after stopping. */
        FusionPoint best=from;
        float low=0.0f,high=1.0f;
        uint32_t i;
        for(i=0U;i<8U;i++){
            const float fraction=(low+high)*0.5f;
            const FusionPoint candidate={from.x_mm+fraction*delta.x_mm,
                                         from.y_mm+fraction*delta.y_mm};
            if(station_step_clear_with_reserve(from,candidate,pose->heading_deg,yaw,reserve,0U)){
                low=fraction;
                best=candidate;
            }else high=fraction;
        }
        const float stop_mm=graded?grade.stop_mm:STATION_STOP_MM;
        if(hypotf(best.x_mm-from.x_mm,best.y_mm-from.y_mm)>stop_mm+STATION_MIN_TRANSLATION_MM){
            s_station_body.target=best;
            return 1U;
        }
    }
    return station_step_clear(pose->position,s_station_body.target,
        pose->heading_deg,s_station_body.target_yaw,0U);
}

static uint32_t station_step_begin(const ChassisZone2CanStatus *can,uint32_t restoring,uint32_t now)
{
    ChassisAutoStatus backend;
    ChassisZone2CanStatus started;
    if (can->state!=CHASSIS_AUTO_IDLE || !ChassisAuto_ReadStatus(&backend) || backend.active ||
        !ChassisAuto_Zone2Begin(ZONE2_RUN_ID,backend.session)) return 0U;
    ChassisAuto_Zone2Read(&started);
    s_session=started.session;
    s_power_epoch=started.power_epoch;
    s_station_body.started_ms=now;
    if(station_graded() && !restoring)g_station_correction_steps++;
    s_station_body.phase=STATION_BODY_ZERO;
    g_low_wheel_hold_ready=g_low_wheel_hold_stage=g_low_wheel_hold_request=0U;
    s_station_body.restoring=restoring;
    s_station_body.source_yaw_correction=0U;
    s_station_body.stream=s_station_body.closing=0U;
    memset(s_station_body.last_raw,0,sizeof(s_station_body.last_raw));
    g_source_body_step_state=1U;
    g_source_body_step_session=s_session;
    g_source_body_step_submitted=0U;
    g_source_align_chain_active=!restoring;
    return 1U;
}

static uint32_t station_step_commands(const FusionObservation *pose,ChassisMotorCommand commands[4],
    uint32_t *at_target,uint16_t limit,uint16_t accel,uint32_t visual)
{
    const StationGrade grade=station_grade();
    const uint32_t graded=visual && station_graded();
    const uint32_t corr_graded=graded||VEHICLE_V5_STATION_CORRECTION_GRADED;
    const float step_mm=corr_graded?grade.distance:STATION_STEP_MM;
    const float reserve=corr_graded?grade.reserve:STATION_SWEEP_RESERVE_MM;
    const float step_deg=(s_station_body.pose_mode==1U && !VEHICLE_V5_STATION_CORRECTION_GRADED)?
        SOURCE_YAW_STEP_DEG:(corr_graded?grade.angle:STATION_STEP_DEG);
    const uint32_t pose_mode=s_station_body.pose_mode;
    const float dx=pose_mode==1U?0.0f:s_station_body.target.x_mm-pose->position.x_mm;
    const float dy=pose_mode==1U?0.0f:s_station_body.target.y_mm-pose->position.y_mm;
    const float distance=pose_mode==1U?0.0f:hypotf(dx,dy);
    const float measured_yaw=(pose_mode!=0U && s_mission.station.kind!=APP_ZONE2_SOURCE)?
        s_live_map_heading_deg:pose->heading_deg;
    const float angle=remainderf(s_station_body.target_yaw-measured_yaw,360.0f);
    const float heading=pose->heading_deg*ZONE2_DEG_TO_RAD;
    const float c=cosf(heading),s=sinf(heading);
    const float mm_s_per_rpm=g_chassis_geometry.wheel_diameter_mm*(180.0f*ZONE2_DEG_TO_RAD/60.0f);
    float brake=accel?sqrtf(2.0f*(float)accel*mm_s_per_rpm*distance):
        (float)limit*mm_s_per_rpm;
    /* Travel at one wire speed unit over one feedback batch. */
    const float quantum_rpm=1.0f/(float)ZDT_EMM_RPM_TO_RAW;
    const float quantum_mm=(float)FUSION_MOTION_FEEDBACK_PERIOD_MS*0.001f*mm_s_per_rpm*quantum_rpm;
    /* V5: the source accepted window is deliberately wider than the coarse one. */
    const float accept_scale=(s_mission.station.kind==APP_ZONE2_SOURCE)?
        VEHICLE_V5_SOURCE_ACCEPT_SCALE:1.0f;
    const float position_stop_mm=fmaxf((graded?grade.stop_mm:STATION_STOP_MM)*accept_scale,quantum_mm);
    if(visual && s_mission.station.kind!=APP_ZONE2_SOURCE && s_station_body.pose_mode==2U && accel)
        brake=fmaxf(quantum_rpm*mm_s_per_rpm,sqrtf(2.0f*(float)accel*mm_s_per_rpm*fmaxf(0.0f,distance-position_stop_mm))-
            (float)accel*mm_s_per_rpm*(float)FUSION_MOTION_FEEDBACK_PERIOD_MS*.001f);
    const float turn_radius_mm=0.5f*(g_chassis_geometry.track_width_mm+g_chassis_geometry.wheelbase_mm);
    const float yaw_stop_deg=fmaxf((s_station_body.pose_mode==1U?(s_mission.station.kind==APP_ZONE2_SOURCE?
        STATION_HWT_READY_DEG:STAGE3_HWT_READY_DEG):(corr_graded?grade.stop_deg:STATION_STOP_DEG))*
        (s_mission.station.kind==APP_ZONE2_SOURCE?VEHICLE_V5_SOURCE_ACCEPT_SCALE:1.0f),
        quantum_mm/(turn_radius_mm*ZONE2_DEG_TO_RAD));
    const float speed_limit=(float)limit; /* V1.19.34 speed law; geometry grading stays. */
    /* V5: the source keeps a slower approach gain cap than the coarse stations. */
    const float gain_cap=visual?
        ((s_mission.station.kind==APP_ZONE2_SOURCE?
            (VEHICLE_V5_STATION_CORRECTION_GRADED?5.0f:2.5f):5.0f)*VEHICLE_V5_SOURCE_CORRECTION_SPEED_SCALE):1.2f;
    const float gain=distance>position_stop_mm?
        fminf(gain_cap,fminf(speed_limit*mm_s_per_rpm,brake)/distance):0.0f;
    const uint32_t source_yaw=s_station_body.source_yaw_correction;
    /* V5: the yaw loop is scaled by the same factor as translation. */
    const float yaw_cap=((graded||VEHICLE_V5_STATION_CORRECTION_GRADED)?20.0f:(source_yaw?SOURCE_YAW_MAX_DEG_S:10.0f))*VEHICLE_V5_SOURCE_CORRECTION_SPEED_SCALE;
    const float yaw_gain=((source_yaw && !VEHICLE_V5_STATION_CORRECTION_GRADED)?SOURCE_YAW_GAIN_S:2.0f)*VEHICLE_V5_SOURCE_CORRECTION_SPEED_SCALE;
    const float yaw_command=fabsf(angle)>yaw_stop_deg?
        fmaxf(-yaw_cap,fminf(yaw_cap,yaw_gain*angle))*ZONE2_DEG_TO_RAD:0.0f;
    ChassisBodyVelocity body;
    ChassisWheelSpeeds wheels;
    if(pose_mode==1U)body=(ChassisBodyVelocity){0.0f,0.0f,yaw_command};
    else body=(ChassisBodyVelocity){gain*(dx*c+dy*s),gain*(dy*c-dx*s),yaw_command};

    if (!(distance<=step_mm+reserve || fabsf(angle)<=2.0f*(graded?step_deg:(source_yaw?SOURCE_YAW_STEP_DEG:STATION_STEP_DEG))) ||
        !station_step_clear(pose->position,pose_mode==1U?pose->position:s_station_body.target,
            pose->heading_deg,s_station_body.target_yaw,s_station_body.turning)) {
        if(distance>step_mm+reserve &&
           fabsf(angle)>2.0f*(graded?step_deg:(source_yaw?SOURCE_YAW_STEP_DEG:STATION_STEP_DEG)))
            station_vision_reject(7U,s_station_vision.frame,angle);
        return 0U;
    }
    *at_target=distance<=position_stop_mm && fabsf(angle)<=yaw_stop_deg;
    if(!Chassis_Inverse(&g_chassis_geometry,&body,(float)limit,&wheels,0))return 0U;
    if(visual && !*at_target) {
        float peak=0.0f;
        uint32_t i;
        for(i=0U;i<4U;i++)peak=fmaxf(peak,fabsf(wheels.rpm[i]));
        /* Scale the whole wheel vector before rounding to preserve its ratios. */
        if(peak>0.0f && peak<quantum_rpm)
            for(i=0U;i<4U;i++)wheels.rpm[i]=(wheels.rpm[i]/peak)*quantum_rpm;
    }
    if(!Chassis_EncodeEmm(&wheels,limit,commands))return 0U;
    if(!visual && !*at_target) {
        float peak=0.0f;
        uint32_t i;
        for(i=0U;i<4U;i++) {
            if(commands[i].speed_raw)return 1U;
            peak=fmaxf(peak,fabsf(wheels.rpm[i]));
        }
        if(peak>0.0f) {
            for(i=0U;i<4U;i++)wheels.rpm[i]=wheels.rpm[i]/peak/(float)ZDT_EMM_RPM_TO_RAW;
            return Chassis_EncodeEmm(&wheels,limit,commands);
        }
    }
    return 1U;
}

static void station_body_service(const ChassisZone2CanStatus *can,const FusionObservation *pose,
    const AppHeadingSource *heading,uint32_t observed,uint32_t now)
{
    ChassisMotorCommand commands[4];
    uint32_t request=g_source_body_step_request,at_target;
    uint32_t i;
    float amount;
    StationVision vision;
    const uint32_t source=s_mission.station.kind==APP_ZONE2_SOURCE;
    const uint32_t corr_unify=VEHICLE_V5_STATION_CORRECTION_GRADED;
    /* V5: the source correction is deliberately slower than the coarse one; the
     * whole source speed profile is scaled, not just its speed limit. */
    /* V5: every station correction runs at VEHICLE_V5_SOURCE_CORRECTION_SPEED_SCALE. */
    const float corr_scale=VEHICLE_V5_SOURCE_CORRECTION_SPEED_SCALE;
    const uint16_t limit=(uint16_t)(((source && !corr_unify)?110.0f:90.0f)*corr_scale+0.5f);
    const uint16_t accel=(uint16_t)(((source && !corr_unify)?70.0f:100.0f)*corr_scale+0.5f);
    const int32_t delta=(int32_t)(((source && !corr_unify)?6.0f:8.0f)*corr_scale+0.5f); /* Slew in encoded speed steps per 80 ms batch. */

    /* Read-only waiting reasons: pose,backend,quiet,hold,speed,stale wheel,busy. */
    g_station_vision_wait_mask=(!observed?1U:0U) |
        (can->state!=CHASSIS_AUTO_IDLE?2U:0U) |
        ((observed && !quiet_since(pose,heading,s_station_body.ready_ms))?4U:0U) |
        (!g_low_wheel_hold_ready?8U:0U) |
        (s_station_body.phase!=STATION_BODY_IDLE?64U:0U);
    for(i=0U;i<4U;i++) {
        if(can->wheel_decirpm[i])g_station_vision_wait_mask|=16U;
        if(!newer(can->wheel_ms[i],s_station_body.ready_ms))g_station_vision_wait_mask|=32U;
    }

    if(!source && !station_correction_budget(now,0U))return;
    if (request==9U) {
        fail(ZONE2_FAULT_STATION);
        return;
    }
    if (s_station_body.phase==STATION_BODY_IDLE) {
        if (s_mission.station_result) return;
        if(source) {
            uint32_t stamp;
            if(!RegionDispatch_ObservationReady(s_mission.station.ticket,&stamp))return;
        }
        if(source) { s_station_body.source_heading_ready=0U; g_v5_source_land_ms=0U; }
        if (!g_low_wheel_hold_ready) {
            if (g_low_wheel_hold_stage==99U) { fail(ZONE2_FAULT_BACKEND);return; }
            if (!observed || can->state!=CHASSIS_AUTO_IDLE ||
                !quiet_since(pose,heading,s_station_body.ready_ms)) return;
            for (i=0U;i<4U;i++)
                if (can->wheel_decirpm[i] || !newer(can->wheel_ms[i],s_station_body.ready_ms)) return;
            if (!g_low_wheel_hold_request && !g_low_wheel_hold_stage)
                g_low_wheel_hold_request=1U;
            return;
        }
        if (!request) {
            if (!observed || can->state!=CHASSIS_AUTO_IDLE ||
                !quiet_since(pose,heading,s_station_body.ready_ms)) return;
            for (i=0U;i<4U;i++) {
                if (can->wheel_decirpm[i] || !newer(can->wheel_ms[i],s_station_body.ready_ms)) return;
            }
            {
                s_station_body.source_yaw_correction=1U;
                if(source && fabsf(remainderf(s_station_body.nominal_yaw-pose->heading_deg,360.0f))
                          <=STATION_HWT_READY_DEG) {
                    s_station_body.source_heading_ready=1U;
                }
                vision=station_vision_take();
                if (vision.pending && vision.request!=7U &&
                    (int32_t)(vision.observed_ms-s_station_body.ready_ms)>0) {
                    if (!station_vision_target(pose,&vision) ||
                        !station_step_commands(pose,commands,&at_target,limit,accel,1U)) {
                        g_source_align_rejected++;return;
                    }
                    if(at_target){g_zone2_vision_at_target_count++;return;}
                } else if(vision.pending && vision.request==7U &&
                    s_mission.station.kind!=APP_ZONE2_STORAGE_STACK &&
                    now-vision.observed_ms<=station_vision_age_ms() &&
                    (int32_t)(vision.observed_ms-s_station_body.ready_ms)>0 &&
                    fabsf(remainderf(s_station_body.nominal_yaw-(source?pose->heading_deg:
                        s_live_map_heading_deg),360.0f))>(source?STATION_HWT_READY_DEG:STAGE3_HWT_READY_DEG)) {
                    /* Close the remaining heading error before accepting a fresh stopped image. */
                    if(!station_hwt_target(pose) ||
                       !station_step_commands(pose,commands,&at_target,limit,accel,1U)) {
                        g_source_align_rejected++;return;
                    }
                } else {
#if VEHICLE_V5_SOURCE_REPEAT_ENABLE
                    /* V5: reaching here means no vision correction is pending, the
                     * wheels are quiet and the pose is fresh - that is the real
                     * "vision alignment finished" instant. Capture the landing now
                     * and compare it against the FIRST visit's landing. */
                    if(source && !g_v5_source_land_ms) {
                        g_v5_source_land_ms=now;
                        g_v5_source_land_x_mm=pose->position.x_mm;
                        g_v5_source_land_y_mm=pose->position.y_mm;
                        g_v5_source_land_yaw_deg=pose->heading_deg;
                        if(!s_v5_source_land_ref_valid) {
                            s_v5_source_land_ref_valid=1U;
                            g_v5_source_land_ref_x_mm=g_v5_source_land_x_mm;
                            g_v5_source_land_ref_y_mm=g_v5_source_land_y_mm;
                            g_v5_source_land_ref_yaw_deg=g_v5_source_land_yaw_deg;
                            g_v5_source_land_ok=1U;
                        } else {
                            g_v5_source_land_ok=(hypotf(g_v5_source_land_x_mm-g_v5_source_land_ref_x_mm,
                                    g_v5_source_land_y_mm-g_v5_source_land_ref_y_mm)<=VEHICLE_V5_SOURCE_REPEAT_POS_MM &&
                                fabsf(remainderf(g_v5_source_land_yaw_deg-g_v5_source_land_ref_yaw_deg,360.0f))
                                    <=VEHICLE_V5_SOURCE_REPEAT_YAW_DEG)?1U:0U;
                        }
                    }
#endif
                    return;
                }
            }
            if(!station_correction_budget(now,1U))return;
            if(!station_step_begin(can,0U,now)){
                station_vision_reject(8U,vision.frame,vision.yaw_deg);
                g_source_align_rejected++;return;
            }
            s_station_body.stream=s_station_body.pose_mode!=1U;
            s_station_body.source_yaw_correction=1U;
            s_station_body.observed_ms=vision.observed_ms;
            if(!source)g_station_stream_update_ms=now_ms();
            g_zone2_vision_handoff_ms=now;g_zone2_vision_handoff_session=s_session;
            if (vision.pending && (vision.request==2U || vision.request==STATION_VISION_XY || vision.request==STATION_VISION_POSE) &&
                ++s_station_translation_epoch==0U) s_station_translation_epoch=1U;
            return;
        }
        if (request==7U) {
            g_source_align_chain_active=0U;
            g_source_body_step_request=0U;
            return;
        }
        if (!observed || can->state!=CHASSIS_AUTO_IDLE ||
            !quiet_since(pose,heading,s_station_body.ready_ms)) return;
        for (i=0U;i<4U;i++) {
            if (can->wheel_decirpm[i] || !newer(can->wheel_ms[i],s_station_body.ready_ms)) return;
        }
        amount=request==2U?g_source_align_distance_mm:g_source_align_turn_deg;
        if (!station_step_target(pose,request,g_source_align_direction,amount,STATION_STEP_DEG) ||
            !station_step_begin(can,0U,now)) {
            g_source_align_rejected++;
            return;
        }
        if(request==2U){if(++s_station_translation_epoch==0U)s_station_translation_epoch=1U;}
        g_source_body_step_request=0U;
        return;
    }
    g_source_body_step_elapsed_ms=now-s_station_body.started_ms;
    if (can->run_id!=ZONE2_RUN_ID || can->session!=s_session ||
        can->power_epoch!=s_power_epoch || can->cause ||
        can->state==CHASSIS_AUTO_FAULT || can->state==CHASSIS_AUTO_CANCELLED) {
        station_vision_fault(VISION_START_BACKEND,can,observed,now_ms());
        fail(ZONE2_FAULT_BACKEND);
        return;
    }
    if (s_station_body.phase==STATION_BODY_STOP) {
        if (can->state==CHASSIS_AUTO_DONE && can->result==1U &&
            can->wheel_quiet && observed && quiet_since(pose,heading,can->stop_ack_ms)) {
            if (!ChassisAuto_Zone2ReleaseCompleted(ZONE2_RUN_ID,can->session)) {
                fail(ZONE2_FAULT_BACKEND);return;
            }
            if(s_station_incoming) {
                FusionObservation arrived=*pose;arrived.stopped=1U;
                if(!Zone2NavSchedule_Arrive(&s_schedule,s_session,true,&arrived,now)) {
                    fail(ZONE2_FAULT_PATH);return;
                }
                g_zone2_completed_legs=s_schedule.leg;
                g_zone2_stop_pose_ms=pose->sample_ms;
                g_zone2_mission_trace.navigation[s_schedule.leg-1U].end_ms=now;
                s_station_incoming=0U;
                RegionDispatch_StationStopped(s_mission.station.ticket);
            }
            taskENTER_CRITICAL();
            if (s_station_body.stream || s_station_body.source_yaw_correction) {
                s_station_vision.pending=0U;
                g_source_align_chain_active=0U;
            }
            s_station_body.source_yaw_correction=0U;
            s_station_body.closing=0U;
            s_station_body.source_heading_ready=0U;
            g_station_correction_yaw_active=0U;
            if(s_station_body.pose_mode==1U)s_station_body.pose_ticket=0U;
            s_station_body.ready_ms=now;
            s_station_body.phase=STATION_BODY_IDLE;
            g_source_body_step_state=3U;
            if (!s_station_body.restoring) g_source_align_command_seq++;
            taskEXIT_CRITICAL();
        } /* Otherwise keep waiting for actual stop evidence. */
        return;
    }
    if (!observed || can->state==CHASSIS_AUTO_STOP ||
        can->state==CHASSIS_AUTO_SETTLE || can->state==CHASSIS_AUTO_DONE) {
        station_vision_fault(observed?VISION_START_STOPPED:VISION_START_POSE,
                             can,observed,now_ms());
        fail(ZONE2_FAULT_SOURCE);
        return;
    }
    if (!can->ready) return;
    if (s_station_body.phase==STATION_BODY_FINAL_ZERO) {
        if (can->ack_generation==s_station_body.zero_generation &&
            can->ack_mask==0x0FU && can->tx_complete_mask==0x0FU &&
            can->zero_confirmed && quiet_since(pose,heading,can->zero_ack_ms)) {
            if (!ChassisAuto_RequestStop()) {
                fail(ZONE2_FAULT_BACKEND);
                return;
            }
            s_station_body.stop_ms=now;
            s_station_body.phase=STATION_BODY_STOP;
        } else if (!submit_zero(can)) {
            fail(ZONE2_FAULT_BACKEND);
        } else {
            /* Keep the existing batch heartbeat while genuine quiet feedback arrives. */
            s_station_body.zero_generation=can->ack_generation+1U;
        }
        return;
    }
    if (s_station_body.phase==STATION_BODY_ZERO) {
        /* 新会话按底层协议先发一次零速首包，ACK后即可纠偏，不等待停稳。
         * 行驶中视觉接入沿用导航会话，不另发零速首包。 */
        if (!can->ack_generation) {
            if (!can->attempt_generation && !submit_zero(can)) {
                station_vision_fault(VISION_START_ZERO_SUBMIT,can,observed,now_ms());
                fail(ZONE2_FAULT_BACKEND);
            }
            return;
        }
        if(can->ack_mask!=0x0FU || can->tx_complete_mask!=0x0FU)return;
        s_station_body.phase=STATION_BODY_TRACK;
        if(!source)g_station_stream_update_ms=now_ms();
    }
    if (s_station_body.stream || s_station_body.source_yaw_correction) {
        if (s_station_body.stream) { /* User-approved fresh visual target updates in one session. */
            vision=station_vision_take();
            if (vision.pending && (int32_t)(vision.observed_ms-s_station_body.observed_ms)>0) {
                FusionObservation history_pose=*pose;
                if(source)s_station_body.observed_ms=vision.observed_ms;
                if (vision.request==7U) {
                    s_station_body.observed_ms=vision.observed_ms;
                    s_station_body.closing=1U;
                } else if(!source && !station_pose_at(vision.observed_ms,&history_pose)) {
                    /* Skip this unresolvable image, not the current valid target.
                     * Do not invent an image pose or refresh its accepted age. */
                    g_source_align_rejected++;
                } else {
                    s_station_body.closing=!station_vision_target(pose,&vision);
                    if(s_station_body.closing)g_source_align_rejected++;
                    else {
                        s_station_body.observed_ms=vision.observed_ms;
                        if(!source)g_station_stream_update_ms=now_ms();
                    }
                    if ((source || !s_station_body.closing) &&
                        (vision.request==2U || vision.request==STATION_VISION_XY || vision.request==STATION_VISION_POSE) && ++s_station_translation_epoch==0U)
                        s_station_translation_epoch=1U;
                }
            }
        }
        if(!source && s_station_body.stream) {
            /* New images still pass the station-specific absolute age,
             * identity and historical-pose checks before adoption. While
             * pursuing the verified world point, time missing updates from
             * actual adoption, not image age plus the next frame interval. */
            const uint32_t current=now_ms();
            if((int32_t)(current-g_station_stream_update_ms)<0 ||
               current-g_station_stream_update_ms>STATION_STREAM_LOST_MS) {
                if(!s_station_body.closing) {
                    g_station_stream_loss_count++;g_station_stream_loss_ms=current;
                }
                s_station_body.closing=1U;
            }
        }
        if (!s_station_body.closing &&
            !station_step_commands(pose,commands,&at_target,limit,accel,1U)) {
            /* Refused sweep/large residual: brake and request a fresh frame. */
            g_source_align_rejected++;s_station_body.closing=1U;
        }
        /* Finish a bounded step at measured arrival, then wait stopped for a new pose frame. */
        if (!s_station_body.closing && at_target) s_station_body.closing=1U;
        at_target=1U;
        for (i=0U;i<4U;i++) {
            int32_t previous=s_station_body.last_raw[i],target=0,change;
            if (!s_station_body.closing) {
                target=(int32_t)commands[i].speed_raw;
                if (commands[i].direction!=g_chassis_forward_direction[i]) target=-target;
            }
            if ((target<0 && previous>0) || (target>0 && previous<0)) target=0;
            change=target-previous;
            if (change>delta) change=delta;
            if (change< -delta) change= -delta;
            target=previous+change;
            commands[i].address=(uint8_t)(i+1U);
            commands[i].direction=(uint8_t)(g_chassis_forward_direction[i]^(target<0));
            commands[i].speed_raw=(uint16_t)(target<0?-target:target);
            s_station_body.last_raw[i]=(int16_t)target;
            if (target) at_target=0U;
        }
        if (!ChassisAuto_Zone2SubmitAt(ZONE2_RUN_ID,s_session,can->ack_generation+1U,
                                      can->next_batch_ms,commands)) fail(ZONE2_FAULT_BACKEND);
        else if (s_station_body.closing && at_target) {
            s_station_body.zero_generation=can->ack_generation+1U;
            s_station_body.phase=STATION_BODY_FINAL_ZERO;
        } else {
            if(station_graded() && !g_station_correction_first_motion_ms)
                g_station_correction_first_motion_ms=now;
            g_source_body_step_submitted++;
        }
        return;
    }
    if (!station_step_commands(pose,commands,&at_target,STATION_CORRECTION_MAX_RPM,0U,0U)) {
        g_source_align_rejected++;
        s_station_body.stream=1U;s_station_body.closing=1U;
        for(i=0U;i<4U;i++)s_station_body.last_raw[i]=(int16_t)(
            (g_chassis_forward_direction[i]?-can->wheel_decirpm[i]:can->wheel_decirpm[i])*
            (int32_t)ZDT_EMM_RPM_TO_RAW/10);
        /* The stream branch slews to zero on the next service. */
        if(!submit_zero(can))fail(ZONE2_FAULT_BACKEND);
    } else if (at_target) {
        /* Formal STOP requires a fully acknowledged zero-speed batch first. */
        if (!submit_zero(can)) {
            fail(ZONE2_FAULT_BACKEND);
            return;
        }
        s_station_body.zero_generation=can->ack_generation+1U;
        s_station_body.phase=STATION_BODY_FINAL_ZERO;
    } else if (!ChassisAuto_Zone2SubmitAt(ZONE2_RUN_ID,s_session,can->ack_generation+1U,
        can->next_batch_ms,commands)) {
        fail(ZONE2_FAULT_BACKEND);
    } else {
        g_source_body_step_submitted++;
    }
}

/* Shared unchanged station-exit evidence, checked before source commit too. */
static uint32_t station_departure_ready(const ChassisZone2CanStatus *can,const FusionObservation *pose,
    const AppHeadingSource *heading,uint32_t observed,uint32_t stamp)
{
    uint32_t i;
    if (!stamp || !observed || !quiet_since(pose,heading,stamp) || !can->feedback_ready ||
        can->state!=CHASSIS_AUTO_IDLE) return 0U;
    for(i=0U;i<4U;i++)
        if(can->wheel_decirpm[i] || !newer(can->wheel_ms[i],stamp)) return 0U;
    return 1U;
}
uint32_t AppZone2_StackCaptureReady(uint32_t ticket)
{
    ChassisZone2CanStatus can;
    FusionObservation pose;
    AppHeadingSource heading;
    uint32_t observed;
    if (!ticket || ticket!=s_mission.station.ticket || g_zone2_phase!=ZONE2_STATION_WAIT ||
        s_mission.station.kind!=APP_ZONE2_STORAGE_STACK || s_station_incoming ||
        s_mission.station_result || SourceBodyStep_Busy() || !g_low_wheel_hold_ready) return 0U;
    ChassisAuto_Zone2Read(&can);
    observed=observation(&can,now_ms(),&pose,&heading);
    return station_departure_ready(&can,&pose,&heading,observed,s_station_body.ready_ms);
}

static uint32_t source_heading_anchor(const ChassisZone2CanStatus *can,
    const FusionObservation *pose,const AppHeadingSource *heading,uint32_t now)
{
    AppMapStationAnchor anchor;
    (void)heading; /* Source carry has no odometry cutover; caller verifies quiet. */
    if(!s_station_fixed.anchor_sequence) {
        /* No source yaw cue is fabricated: this is a measured-reference choice. */
        const float trim=remainderf(pose->heading_deg-90.0f,360.0f);
        const float delta=remainderf(trim-s_schedule.heading_trim_deg,360.0f);
        const uint32_t sequence=AppOdometry_RequestSourceHeadingAnchor(s_schedule.run_id,
            s_schedule.start_id,VEHICLE_MAP_VERSION,can->power_epoch,s_mission.station.ticket,delta);
        if(!sequence){station_vision_reject(8U,0U,delta);fail(ZONE2_FAULT_SOURCE);return 0U;}
        s_station_fixed.anchor_sequence=sequence;s_station_fixed.request_ms=now;
        s_station_fixed.aligned=pose->position;s_station_fixed.aligned_yaw=pose->heading_deg;
        s_station_fixed.heading_delta_deg=delta;s_station_fixed.navigation_trim_deg=trim;
        g_source_heading_trim_deg=trim;
        g_source_measured_heading_deg=pose->heading_deg;g_source_heading_delta_deg=delta;
        g_source_heading_capture_ms=now;g_source_heading_capture_count++;
        return 0U;
    }
    AppOdometry_ReadStationAnchor(&anchor);
    if(anchor.sequence!=s_station_fixed.anchor_sequence || anchor.ticket!=s_mission.station.ticket ||
       anchor.cell!=14U || anchor.run_id!=s_schedule.run_id || anchor.start_id!=s_schedule.start_id ||
       anchor.power_epoch!=can->power_epoch || anchor.map_version!=VEHICLE_MAP_VERSION ||
       anchor.state==4U || (anchor.state!=3U && now-s_station_fixed.request_ms>=2500U)) {
        fail(ZONE2_FAULT_SOURCE);return 0U;
    }
    if(anchor.state!=3U)return 0U; /* No map cutover; caller checked measured quiet. */
    s_schedule.heading_trim_deg=s_station_fixed.navigation_trim_deg;
    return 1U;
}
uint32_t AppZone2_SourceDepartureReady(uint32_t ticket)
{
    ChassisZone2CanStatus can;
    FusionObservation pose;
    AppHeadingSource heading;
    uint32_t observed;
    if (!ticket || ticket!=s_mission.station.ticket || g_zone2_phase!=ZONE2_STATION_WAIT ||
        s_mission.station.kind!=APP_ZONE2_SOURCE || SourceBodyStep_Busy()) return 0U;
    ChassisAuto_Zone2Read(&can);
    observed=observation(&can,now_ms(),&pose,&heading);
    if(!station_departure_ready(&can,&pose,&heading,observed,s_station_body.ready_ms))return 0U;
    /* Complete the reference ACK before RegionDispatch starts its existing
     * 800ms wheel-start ACK budget. No source rotation or fixed XY reset. */
    return source_heading_anchor(&can,&pose,&heading,now_ms());
}
static void wait_at_station(const ChassisZone2CanStatus *can,const FusionObservation *pose,
    const AppHeadingSource *heading,uint32_t observed,uint32_t now)
{
    uint32_t result,stamp;
    if(observed)station_pose_remember(pose);
    taskENTER_CRITICAL();
    result=s_mission.station_result;
    stamp=s_station_body.ready_ms;
    taskEXIT_CRITICAL();
    /* v1.19.23: a release in progress must not starve the station body.
     * The body owns vision correction and yaw alignment, so it is serviced
     * whenever the station action has no result yet (V1.19.15 behaviour).
     * Only the leftover time is used to pre-plan the next leg. */
    if (SourceBodyStep_Busy() || !result) {
        station_body_service(can,pose,heading,observed,now);
        if (!result && observed && s_station_body.phase==STATION_BODY_IDLE &&
            (RegionDispatch_ReleasePreparing(s_mission.station.ticket) ||
             (s_mission.station.kind!=APP_ZONE2_SOURCE && g_station_correction_result==2U))) {
            /* Pure computation overlaps the existing arm work; it authorizes no motion. */
            Zone2NavSchedule_PrepareWhileHeld(&s_schedule,pose,now);
            if(s_schedule.phase==ZONE2_SCHEDULE_READY && s_schedule.plan.valid &&
               s_prepared_reference_generation!=s_schedule.plan_generation &&
               Zone2NavPath_ReturnStopValid(&s_schedule.route,&s_schedule.plan) &&
               Zone2MotionReference_PrepareRoute(&s_schedule.plan,&s_trajectory,&s_schedule.route) &&
               s_trajectory.section_count>0U && s_trajectory.section_count<=ZONE2_MOTION_SECTION_COUNT)
                s_prepared_reference_generation=s_schedule.plan_generation;
        }
        return;
    }
    if (result==2U) {
        fail(ZONE2_FAULT_STATION);
        return;
    }
    if (result && result!=1U && result!=APP_ZONE2_STATION_ACTION_COMPLETE_UNVERIFIED) return;
    if(s_station_fixed.anchor_sequence) {
        AppMapStationAnchor a;AppOdometry_ReadStationAnchor(&a);
        if(a.sequence!=s_station_fixed.anchor_sequence || a.ticket!=s_mission.station.ticket ||
           a.run_id!=s_schedule.run_id || a.start_id!=s_schedule.start_id ||
           a.power_epoch!=can->power_epoch || a.map_version!=VEHICLE_MAP_VERSION ||
           a.cell!=s_mission.station.cell || a.state==4U ||
           (a.state!=3U && now-s_station_fixed.request_ms>=2500U)) {
            fail(ZONE2_FAULT_SOURCE);return;
        }
        if(a.state!=3U || !observed || (s_mission.station.kind!=APP_ZONE2_SOURCE &&
            !quiet_since(pose,heading,a.applied_ms)))return;
    }
    if (!station_departure_ready(can,pose,heading,observed,stamp)) return;
    /* Arm is stowed. Recheck the HWT target already corrected before arm work;
     * skip the old 0.15-degree tail when the V1 two-degree criterion is met. */
    if(VEHICLE_V5_DEPARTURE_HEADING_RESTORE &&
       s_mission.station.kind!=APP_ZONE2_SOURCE && s_station_fixed.anchor_sequence &&
       !s_station_fixed.vision_sequence) {
        const float error=remainderf(s_station_body.nominal_yaw-s_live_map_heading_deg,360.0f);
        g_station_departure_yaw_error_deg=error;
        if(fabsf(error)>STAGE3_HWT_READY_DEG) {
            if(!station_hwt_target(pose)) {
                g_source_align_rejected++;return;
            }
            if(!station_step_begin(can,1U,now)) {
                station_vision_reject(8U,s_station_fixed.vision_sequence,error);
                g_source_align_rejected++;return;
            }
            s_station_body.source_yaw_correction=1U;g_station_departure_restore_starts++;
            return;
        }
    }
    if(s_mission.station.kind!=APP_ZONE2_SOURCE && !s_station_fixed.anchor_sequence) {
        uint32_t sequence;
        if(s_station_fixed.ticket!=s_mission.station.ticket || !s_station_fixed.vision_run ||
           !s_station_fixed.vision_pose || !s_station_fixed.vision_sequence ||
           s_station_fixed.translation_epoch!=s_station_translation_epoch ||
           hypotf(pose->position.x_mm-s_station_fixed.aligned.x_mm,
                  pose->position.y_mm-s_station_fixed.aligned.y_mm)>s_config.position_tolerance_mm) {
            fail(ZONE2_FAULT_STATION);return;
        }
        sequence=AppOdometry_RequestStationVisualAnchor(s_schedule.run_id,s_schedule.start_id,
            VEHICLE_MAP_VERSION,can->power_epoch,s_mission.station.ticket,s_mission.station.cell,
            s_station_fixed.heading_delta_deg);
        if(!sequence){fail(ZONE2_FAULT_SOURCE);return;}
        s_station_fixed.anchor_sequence=sequence;s_station_fixed.request_ms=now;return;
    }
#if VEHICLE_V5_SOURCE_REPEAT_ENABLE
    /* V5: source repeatability. Visit 1 of this run stores the reference pose;
     * later visits compare against it and put the body back on that same
     * heading before the next leg is released. */
    if(s_mission.station.kind==APP_ZONE2_SOURCE) {
        if(!s_v5_source_ref_valid) {
            s_v5_source_ref_valid=1U;g_v5_source_visit_count=1U;
            g_v5_source_ref_x_mm=pose->position.x_mm;
            g_v5_source_ref_y_mm=pose->position.y_mm;
            g_v5_source_ref_yaw_deg=pose->heading_deg;
            g_v5_source_dx_mm=g_v5_source_dy_mm=g_v5_source_dyaw_deg=0.0f;
            g_v5_source_repeat_ok=1U;
        } else {
            const float rex=pose->position.x_mm-g_v5_source_ref_x_mm;
            const float rey=pose->position.y_mm-g_v5_source_ref_y_mm;
            const float rxy=hypotf(rex,rey);
            g_v5_source_visit_count++;
            g_v5_source_dx_mm=rex;g_v5_source_dy_mm=rey;
            g_v5_source_dyaw_deg=remainderf(pose->heading_deg-g_v5_source_ref_yaw_deg,360.0f);
            /* V5: repeatable only if the vision-alignment landing matched visit 1
             * AND the post-rotation departure heading matches it too. */
            g_v5_source_repeat_ok=(g_v5_source_land_ok &&
                rxy<=VEHICLE_V5_SOURCE_REPEAT_POS_MM &&
                fabsf(g_v5_source_dyaw_deg)<=VEHICLE_V5_SOURCE_REPEAT_YAW_DEG)?1U:0U;
            /* Compare visits for diagnostics; depart from the current pose. */
        }
    }
#endif
    if(s_mission.station.kind==APP_ZONE2_SOURCE &&
       !source_heading_anchor(can,pose,heading,now))return;
    /* XY anchoring preserves the inherited HWT/route heading trim. */
    /* Reuse only after a fresh pose/reference/geometry check; a miss replans. */
    Zone2NavSchedule_PrepareWhileHeld(&s_schedule,pose,now);
    s_zone2_heading_controller=(HeadingHoldController){0};
    g_zone2_mission_trace.station[s_mission.station.leg-2U].end_ms=now;
    if(s_mission.station.kind==APP_ZONE2_SOURCE)g_region_source_departure_prepare_ms=now_ms();
    g_zone2_phase=ZONE2_PREPARE;
}

/* v1.9 transfers directly at a fresh fixed-view observation; existing
 * wheel slew limits and final real STOP/quiet confirmation remain. */

/* 剩余距离达到集中配置值时仅发布一次工位票据，此处不放行抓取。 */
static uint32_t approach_service(const FusionObservation *pose,uint32_t now)
{
    FusionMotionVector endpoint;
    uint32_t i,last_turn=0xffffffffU;
    float remaining;
    const uint32_t last=s_trajectory.section_count?s_trajectory.section_count-1U:0U;
    if(s_schedule.leg<1U || s_schedule.leg>6U || !s_trajectory.section_count)return 0U;
    if(!Zone2MotionReference_Sample(&s_trajectory,last,
         (int32_t)s_trajectory.sections[last].duration_ms,&endpoint))return 0U;
    remaining=hypotf(pose->position.x_mm-endpoint.x,pose->position.y_mm-endpoint.y);
    g_zone2_station_remaining_mm=remaining;
    for(i=0U;i<s_trajectory.section_count;i++)
        if(s_trajectory.spans[s_trajectory.sections[i].first_span].kind==2U)last_turn=i;
    if(last_turn!=0xffffffffU && s_section==last_turn && !g_station_turn_started_ms) {
        const Zone2MotionSpan *turn=&s_trajectory.spans[s_trajectory.sections[last_turn].first_span];
        if(fabsf(remainderf(pose->heading_deg-turn->data.turn.start_rad/ZONE2_DEG_TO_RAD,360.0f))>0.1f)
            g_station_turn_started_ms=now;
    }
    /* Source observation arms stay stowed until navigation STOP is complete. */
    if(s_schedule.leg==1U || s_schedule.leg==4U)return 0U;
    if(!s_station_incoming) {
        /* 到导航终点剩余30cm时准备；按真实反馈接入视觉，不以定时替代到位。 */
        if(remaining>((s_schedule.leg==1U || s_schedule.leg==4U)?
            VEHICLE_SOURCE_PREPARE_DISTANCE_MM:VEHICLE_STATION_PREPARE_DISTANCE_MM))return 0U;
        if(last_turn!=0xffffffffU && s_section<last_turn)return 0U;
        if(!offer_station(now,pose,s_schedule.leg,1U)){fail(ZONE2_FAULT_STATION);return 1U;}
        g_zone2_preparation_ms=g_zone2_approach_ms=g_station_prepare_publish_ms=now;
        g_station_prepare_publish_remaining_mm=remaining;
    }
    /* Approach only prepares the observation mechanism. Navigation keeps
     * chassis ownership through its terminal heading, acknowledged STOP,
     * measured standstill and completed-session release. No30mm takeover. */
    return 0U;
}

static uint32_t offer_station(uint32_t now,const FusionObservation *pose,uint32_t index,uint32_t early)
{
    static const uint8_t kinds[6]={APP_ZONE2_SOURCE,APP_ZONE2_ROUGH,APP_ZONE2_STORAGE_BASE,
        APP_ZONE2_SOURCE,APP_ZONE2_ROUGH,APP_ZONE2_STORAGE_STACK};
    AppZone2Station station={0};
    Zone2NavLeg leg;
    uint8_t i,offset;

    if (index<1U || index>6U ||
        !Zone2NavPath_Leg(s_schedule.start_id,index,&leg) || !scan_has_code()) return 0U;
    station.leg=(uint8_t)(index+1U);
    station.ticket=s_mission.station.ticket+1U;
    station.run_id=s_schedule.run_id;
    station.cell=leg.goal;
    station.kind=kinds[station.leg-2U];
    station.batch=station.leg<5U?1U:2U;
    offset=station.batch==1U?0U:8U;
    memcpy(station.task_code,s_mission.task_code,sizeof(station.task_code));
    for (i=0U;i<3U;i++) {
        station.colors[i]=(uint8_t)(station.task_code[offset+i]-'0');
        if (station.kind==APP_ZONE2_SOURCE) {
            if (s_mission.slots[i]) return 0U;
            continue;
        }
        if (s_mission.slots[i]!=station.colors[i]) return 0U;
        if (station.kind!=APP_ZONE2_STORAGE_STACK) {
            station.rings[i]=(uint8_t)(station.task_code[offset+4U+i]-'0');
        } else {
            station.rings[i]=storage_ring_for_color(station.colors[i]);
            if (!station.rings[i]) return 0U;
        }
    }
#if APP_ZONE2_UNVERIFIED_TRIAL_ENABLE
    if (station.kind==APP_ZONE2_STORAGE_BASE) {
        for (i=0U;i<3U;i++)
            s_mission.planned_base_color[station.rings[i]]=station.colors[i];
    }
#endif
    taskENTER_CRITICAL();
    s_mission.station=station;
    s_stack_visual_goal.frame=0U;
    memset(&s_station_vision,0,sizeof(s_station_vision));
    s_station_vision_last_pose=s_station_vision_last_frame=0U;
    memset(&s_station_fixed,0,sizeof(s_station_fixed));
    s_mission.receipt_count=0U;
    s_mission.station_result=0U;
    s_station_body.anchor=pose->position;
    /* Use the route table heading in the initialized HWT map frame. */
    s_station_body.nominal_yaw=leg.goal_heading_deg;
    s_prepared_reference_generation=0U;
    s_station_pose_count=s_station_pose_head=0U;
    s_station_correction_started=0U;
    g_station_correction_steps=g_station_correction_elapsed_ms=0U;
    g_station_correction_started_ms=g_station_correction_first_motion_ms=0U;
    g_station_correction_tier=g_station_correction_result=0U;
    g_station_correction_notice_mask=0U;g_station_stream_update_ms=0U;
    g_station_correction_phase=0U;g_station_correction_yaw_active=0U;
    s_station_body.pose_phase=s_station_body.pose_yaw_active=s_station_body.pose_ticket=0U;
    g_station_correction_residual_mm=g_station_correction_residual_deg=0.0f;
    g_station_vision_quality_known=0U;
    g_station_vision_xy_spread_um=g_station_vision_yaw_spread_mdeg=0xFFFFFFFFU;
    s_station_body.source_heading_ready=0U;
    s_station_body.ready_ms=pose->sample_ms;
    g_zone2_mission_trace.station[station.leg-2U].start_ms=now;
    s_station_incoming=early;
    if(!early){s_station_body.ready_ms=now;g_zone2_phase=ZONE2_STATION_WAIT;}
    taskEXIT_CRITICAL();
    return 1U;
}
#endif

static void restart_settled_heading(ChassisZone2CanStatus *can,
    const FusionObservation *pose,const FusionMotionVector *endpoint,uint32_t now)
{
    ChassisAutoStatus backend;ChassisZone2CanStatus started;
    /* Caller already has real acknowledged STOP, measured quiet/fresh pose.
     * Reuse existing swept-body refusal; no motion is admitted through an
     * invalid route/session or a genuine driver/map fault. */
    if(s_recovery_leg!=s_schedule.leg || s_recovery_section!=s_section) {
        s_recovery_leg=s_schedule.leg;s_recovery_section=s_section;
        g_zone2_endpoint_recovery_attempts=0U;
    }
    if(g_zone2_endpoint_recovery_attempts>=ENDPOINT_RECOVERY_MAX_ATTEMPTS) {
        g_zone2_endpoint_recovery_reason=1U;reference_fault(__LINE__);return;
    }
    g_zone2_endpoint_recovery_attempts++;g_zone2_endpoint_recovery_reason=0U;
    if(s_schedule.phase!=ZONE2_SCHEDULE_ACTIVE || s_schedule.session!=s_session) {
        g_zone2_endpoint_recovery_reason=2U;reference_fault(__LINE__);return;
    }
#if APP_ZONE2_MISSION_ENABLE
    {
        const FusionPoint target={endpoint->x,endpoint->y};
        const float yaw=endpoint->yaw/ZONE2_DEG_TO_RAD;
        /* The on-route parking correction uses the planned position budget.
         * Station vision steps keep their additional travel reserve. */
        const uint32_t parking=return_terminal_section();
        const float reserve=parking?0.0f:STATION_SWEEP_RESERVE_MM;
        if(!station_step_clear_with_reserve(pose->position,target,s_live_map_heading_deg,yaw,reserve,1U) ||
           (parking && !station_step_clear_with_reserve(pose->position,target,pose->heading_deg,yaw,reserve,1U))) {
            g_zone2_endpoint_recovery_reason=3U;reference_fault(__LINE__);return;
        }
    }
#endif
    if(!ChassisAuto_Zone2ReleaseCompleted(ZONE2_RUN_ID,can->session)) {
        g_zone2_endpoint_recovery_reason=4U;fail(ZONE2_FAULT_BACKEND);return;
    }
    if(!ChassisAuto_ReadStatus(&backend) || backend.active) {
        g_zone2_endpoint_recovery_reason=5U;fail(ZONE2_FAULT_BACKEND);return;
    }
    if(!ChassisAuto_Zone2Begin(ZONE2_RUN_ID,backend.session)) {
        g_zone2_endpoint_recovery_reason=6U;fail(ZONE2_FAULT_BACKEND);return;
    }
    ChassisAuto_Zone2Read(&started);
    if(started.power_epoch!=s_power_epoch) {
        g_zone2_endpoint_recovery_reason=7U;fail(ZONE2_FAULT_BACKEND);return;
    }
    s_session=started.session;
    /* Same active path/leg; bind its replacement backend session without
     * publishing an arrival, changing odometry, or counting another leg. */
    s_schedule.session=s_session;
    s_endpoint_recovery=1U;s_station_stop=0U;s_generation=0U;
    s_correction=s_proposed=(FusionMotionVector){0};
    s_zone2_heading_controller=(HeadingHoldController){0};
    g_zone2_endpoint_recovery_count++;g_zone2_endpoint_recovery_ms=now;
    g_zone2_phase=ZONE2_ZERO;
}
static void advance_after_stop(ChassisZone2CanStatus *can,FusionObservation *pose,uint32_t now)
{
    FusionMotionVector endpoint;
    if (!s_station_stop) {
        fail(ZONE2_FAULT_SOURCE);
        return;
    }
    if (!Zone2MotionReference_Sample(&s_trajectory,s_section,
        (int32_t)s_trajectory.sections[s_section].duration_ms,&endpoint)) {
        reference_fault(__LINE__);
        return;
    }
    if(!(hypotf(pose->position.x_mm-endpoint.x,pose->position.y_mm-endpoint.y)<=
        s_config.position_tolerance_mm)) {
        /* Do not accept a displaced STOP or widen the 5mm tolerance. Reuse
         * the existing same-endpoint recovery only within the established
         * single-step distance; its route/session/sweep/ACK checks remain. */
        if(hypotf(pose->position.x_mm-endpoint.x,pose->position.y_mm-endpoint.y)<=STATION_STEP_MM)
            restart_settled_heading(can,pose,&endpoint,now);
        else reference_fault(__LINE__);
        return;
    }
    /* Completion acceptance2deg is distinct from the unchanged V1.13
     * 1deg geometric reserve; neither bypasses actual body clearance. */
    if(!(fabsf(remainderf(s_live_map_heading_deg-endpoint.yaw/ZONE2_DEG_TO_RAD,360.0f))<=2.0f) ||
       (return_terminal_section() && !return_pose_inside(pose))){
        restart_settled_heading(can,pose,&endpoint,now);return;
    }
    pose->stopped=1U;
    if(s_schedule.leg+1U==ZONE2_NAV_LEGS &&
       !Zone2NavPath_ReturnComplete(&s_schedule.plan.input,pose->position,pose->heading_deg,
         s_config.position_budget_mm,s_config.heading_budget_deg,1U))return;
#if APP_ZONE2_MISSION_ENABLE
    const uint32_t arriving_leg=s_schedule.leg;
#endif
    if (!Zone2NavSchedule_Arrive(&s_schedule,s_session,true,pose,now)) {
        fail(ZONE2_FAULT_PATH);
        return;
    }
#if APP_ZONE2_MISSION_ENABLE
    if(s_schedule.leg==arriving_leg) {
        release_to_prepare(can);
        return;
    }
    if(arriving_leg<=1U && s_schedule.leg==2U) {
        if(!scan_has_code()) {
            if(s_qr_retried || !Zone2NavSchedule_RetryQr(&s_schedule,s_session,pose,now)) {
                fail(ZONE2_FAULT_QR);
                return;
            }
            s_qr_retried=1U;
            release_to_prepare(can);
            return;
        }
    }
#endif
    s_endpoint_recovery=0U;
    g_zone2_completed_legs=s_schedule.leg;
    g_zone2_stop_pose_ms=pose->sample_ms;
#if APP_ZONE2_MISSION_ENABLE
    g_zone2_mission_trace.navigation[s_schedule.leg-1U].end_ms=now;
    if (s_schedule.leg==1U) {
        taskENTER_CRITICAL();
        if(!scan_has_code())g_zone2_mission_trace.scan_start_ms=now;
        g_zone2_phase=ZONE2_QR_WAIT;
        taskEXIT_CRITICAL();
    } else if (s_schedule.phase==ZONE2_SCHEDULE_DONE) {
        finish_navigation();
    } else if (!ChassisAuto_Zone2ReleaseCompleted(ZONE2_RUN_ID,can->session)) {
        fail(ZONE2_FAULT_BACKEND);
    } else if(s_station_incoming && s_mission.station.leg==s_schedule.leg) {
        s_station_incoming=0U;s_station_body.ready_ms=now;
        memset(&s_station_vision,0,sizeof(s_station_vision));
        s_station_vision_last_pose=s_station_vision_last_frame=0U;
        g_zone2_phase=ZONE2_STATION_WAIT;
        RegionDispatch_StationStopped(s_mission.station.ticket);
    } else if (!offer_station(now,pose,s_schedule.leg-1U,0U)) {
        fail(ZONE2_FAULT_STATION);
    }
#else
    if (s_schedule.phase==ZONE2_SCHEDULE_DONE) {
        finish_navigation();
    } else if (ChassisAuto_Zone2ReleaseCompleted(ZONE2_RUN_ID,can->session)) {
        s_prepare_ms=now;
        g_zone2_phase=ZONE2_PREPARE;
    } else {
        fail(ZONE2_FAULT_BACKEND);
    }
#endif
}
#endif

void AppZone2_RequestStart(void)
{
    uint32_t reason=0U,restart=0U,zone;
    taskENTER_CRITICAL();
    if (g_boot_app_init_done!=1U) reason=1U;
    else if (s_start_request || s_restart_request) reason=3U;
    else if (g_zone2_phase==ZONE2_IDLE) { /* plain start */ }
    else if (g_zone2_phase==ZONE2_FAILED || g_zone2_phase==ZONE2_SHADOW_DONE
#if APP_ZONE2_MISSION_ENABLE
             || g_zone2_phase==ZONE2_MISSION_DONE
#endif
             || g_zone2_phase==ZONE2_DONE) {
        if (zone2_quiescent()) restart=1U; else reason=2U;
    } else reason=4U;
    if (reason) { g_v5_start_refuse_reason=reason;g_v5_start_refused++; }
    else if (restart) s_restart_request=1U;
    else {
        zone=RadarZoneSwitch_Lock();
        if (zone==1U || zone==2U) {
            s_zone_locked=zone;
#if APP_ZONE2_MISSION_ENABLE
            g_zone2_mission_trace.key_ms=now_ms();
#endif
            s_start_request=1U;
        } else if (zone) RadarZoneSwitch_Unlock();
        else reason=5U;
        if (reason) { g_v5_start_refuse_reason=reason;g_v5_start_refused++; }
    }
    taskEXIT_CRITICAL();
}

uint32_t AppZone2_CanPermit(uint32_t slot_ms)
{
    ChassisZone2CanStatus can;
    AppHeadingSource heading;
    AppMapPose map;
    uint32_t now=now_ms();
    (void)slot_ms;
    if (!healthy(1U) || !current_map()) return 0U;
    if (g_zone2_phase!=ZONE2_ZERO && g_zone2_phase!=ZONE2_TRACK &&
        g_zone2_phase!=ZONE2_SECTION_ZERO
#if APP_ZONE2_MISSION_ENABLE
        && !(g_zone2_phase==ZONE2_STATION_WAIT && SourceBodyStep_WheelWindow())
#endif
        ) return 0U;
    ChassisAuto_Zone2Read(&can);
    return can.session==s_session && sources(&can,&now,&map,&heading);
}

#if APP_ZONE2_POSE_TRACE_ENABLE
static void zone2_step(void)
#else
void AppZone2_Step(void)
#endif
{
    ChassisZone2CanStatus can;
    ChassisAutoStatus backend;
    FusionObservation pose;
#if !APP_ZONE2_NAV_MOTION_ENABLE
    FusionOutput desired;
#endif
    AppHeadingSource heading;
    Zone2SchedulePhase schedule_phase;
    uint32_t now=now_ms(), observed;

    BootReady_BeepStep();

    if (s_restart_request) {
        uint32_t held_zone;
        taskENTER_CRITICAL();
        s_restart_request=0U;
        if (zone2_quiescent()) {
            zone2_rearm();
            g_v5_start_restarted++;
            held_zone=RadarZoneSwitch_Lock();
            if (held_zone==1U || held_zone==2U) {
                s_zone_locked=held_zone;
#if APP_ZONE2_MISSION_ENABLE
                g_zone2_mission_trace.key_ms=now;
#endif
                s_start_request=1U;
            } else if (held_zone) RadarZoneSwitch_Unlock();
            else { g_v5_start_refuse_reason=5U;g_v5_start_refused++; }
        } else { g_v5_start_refuse_reason=2U;g_v5_start_refused++; }
        taskEXIT_CRITICAL();
    }

    if (g_zone2_phase==ZONE2_IDLE) {
        taskENTER_CRITICAL();
        if (s_start_request) {
            s_start_request=0U;
            s_begin_ms=now;
            g_zone2_phase=ZONE2_WAIT_READY;
        }
        taskEXIT_CRITICAL();
#if APP_ZONE2_POSE_TRACE_ENABLE
        if (g_zone2_phase==ZONE2_WAIT_READY && !g_zone2_pose_trace.state) {
            g_zone2_pose_trace.magic=ZONE2_TRACE_MAGIC;
            Zone2NavSchedule_TraceStart(s_begin_ms);
            trace_capture(s_begin_ms,0U);
            g_zone2_pose_trace.state=ZONE2_TRACE_CAPTURE;
        }
#endif
    }
    if (g_zone2_phase==ZONE2_FAILED) {
        if (s_primed && !g_chassis_auto_active) {
            (void)ChassisAuto_Zone2Disarm();
            s_primed=0U;
        }
        return;
    }
#if APP_ZONE2_MISSION_ENABLE
    if (g_zone2_phase==ZONE2_MISSION_DONE) return;
#endif
    if (g_zone2_phase==ZONE2_IDLE || g_zone2_phase==ZONE2_SHADOW_DONE || g_zone2_phase==ZONE2_DONE) return;
    if (!healthy(2U)) {
        fail(ZONE2_FAULT_HEALTH);
        return;
    }
    if (g_zone2_phase==ZONE2_WAIT_READY) {
        if (s_startup_axes_started && g_startup_axes_state>=5U) {
            fail(ZONE2_FAULT_HEALTH); return;
        }
        if (g_can_test_result==1U && g_safety_ready && s_zone_locked &&
            !g_rtos_fault && !g_safety_fault && !g_can_ctrl_fault_latched) {
            /* Prime opens real wheel feedback while inactive; motion begins only after homing. */
            if (!s_primed) {
                if (!ChassisAuto_Zone2Prime(ZONE2_RUN_ID)) {
                    fail(ZONE2_FAULT_BACKEND);
                    return;
                }
                s_primed=1U;
            }
            if (!s_startup_axes_started) {
                if (!StartupAxes_Begin()) { fail(ZONE2_FAULT_HEALTH); return; }
                s_startup_axes_started=1U;
            }
            if (!StartupAxes_Holding()) return;
#if APP_ZONE2_MISSION_ENABLE
            {
                uint32_t ready=RegionDispatch_StartupReferencesReady();
                if(ready==2U){fail(ZONE2_FAULT_HEALTH);return;}
                if(ready!=1U)return;
            }
#endif
            if (!Zone2NavSchedule_Start(&s_schedule,ZONE2_RUN_ID,(uint8_t)s_zone_locked,
                VEHICLE_MAP_VERSION,true,&s_config,VEHICLE_V5_ROUTE_SPEED_MM_S)) {
                StartupAxes_Cancel();
                fail(ZONE2_FAULT_PATH);
                return;
            }
            AppOdometry_RequestMapRun(ZONE2_RUN_ID,s_zone_locked);
#if APP_ZONE2_NAV_MOTION_ENABLE && !APP_ZONE2_MISSION_ENABLE
            s_prepare_ms=now;
#endif
            g_zone2_phase=ZONE2_PREPARE;
            return;
        }
#if !APP_ZONE2_MISSION_ENABLE
        /* Startup readiness has no business total-duration deadline. */
#endif
        return;
    }
    ChassisAuto_Zone2Read(&can);
    observed=observation(&can,now,&pose,&heading);
    if (observed) now=pose.now_ms;
#if APP_ZONE2_MISSION_ENABLE
    if (g_zone2_phase==ZONE2_QR_WAIT) {
        if (!current_map()) { fail(ZONE2_FAULT_PATH); return; }
        wait_at_scan(&can,&pose,&heading,observed,now);
        return;
    }
    if (g_zone2_phase==ZONE2_STATION_WAIT) {
        if (!current_map()) { fail(ZONE2_FAULT_PATH); return; }
        wait_at_station(&can,&pose,&heading,observed,now);
        return;
    }
#endif
    schedule_phase=Zone2NavSchedule_Poll(&s_schedule,observed?&pose:0,now);
    if (schedule_phase==ZONE2_SCHEDULE_FAILED) {
        fail(ZONE2_FAULT_PATH);
        return;
    }
    if (g_zone2_phase==ZONE2_PREPARE && observed && schedule_phase==ZONE2_SCHEDULE_READY &&
        g_can_guard_ready==1U) {
        pose.identity=s_schedule.plan.input.identity;
#if APP_ZONE2_NAV_MOTION_ENABLE
        uint32_t expected_sections,attempt,prepared,reference_ready=0U;
        /* A valid raw direct candidate gets the complete motion check first.
         * Reuse existing storage for one bounded configured-return retry. */
        for(attempt=0U;attempt<2U;attempt++) {
            expected_sections=1U+
                (fabsf(remainderf(s_schedule.plan.input.config.start_heading_deg-
                    s_schedule.plan.hold_heading_deg,360.0f))>=0.001f)+
                (fabsf(remainderf(s_schedule.plan.input.config.goal_heading_deg-
                    s_schedule.plan.hold_heading_deg,360.0f))>=0.001f);
            if (!Zone2NavPath_ReturnStopValid(&s_schedule.route,&s_schedule.plan)) {
                reference_fault(__LINE__);
                return;
            }
            if(s_schedule.route.return_stop_node) expected_sections++;
            if(s_schedule.route.entry_needed) expected_sections++;
            prepared=s_prepared_reference_generation==s_schedule.plan_generation && s_schedule.plan.valid;
            if(!prepared)prepared=Zone2MotionReference_PrepareRoute(&s_schedule.plan,&s_trajectory,&s_schedule.route);
            if(s_schedule.leg<ZONE2_NAV_LEGS) {
                g_zone2_sections_expected[s_schedule.leg]=expected_sections;
                g_zone2_sections_actual[s_schedule.leg]=s_trajectory.section_count;
            }
            /* Same acceptance as upstream continuous navigation; never force a count. */
            if (prepared && s_trajectory.section_count>0U &&
                s_trajectory.section_count<=ZONE2_MOTION_SECTION_COUNT) {
                reference_ready=1U;
                break;
            }
            if(attempt || !Zone2NavPath_RawDirectValid(&s_schedule.route,&s_schedule.plan) ||
               (s_schedule.leg!=2U && s_schedule.leg!=5U) ||
               s_schedule.plan.input.identity.path_id!=s_schedule.leg+1U) break;
            {
                Zone2NavPathResult retry=Zone2NavPath_PrepareReturn(&s_schedule.map,
                    s_schedule.leg,&s_schedule.geometry,&s_schedule.route,&s_schedule.plan);
                if(retry!=ZONE2_NAV_OK) {
                    s_schedule.error=retry;
                    fail(ZONE2_FAULT_PATH);
                    return;
                }
            }
        }
        if(!reference_ready) {
            reference_fault(__LINE__);
            return;
        }
        s_endpoint_recovery=0U;s_section=0U;g_station_turn_started_ms=0U;
        s_recovery_leg=s_recovery_section=0xffffffffU;
        g_zone2_endpoint_recovery_attempts=g_zone2_endpoint_recovery_reason=0U;
        s_station_stop=0U;
        g_zone2_reference_status=FUSION_TURN_START;
#else
        g_zone2_reference_status=FusionReference_Step(&s_schedule.plan,&s_reference,&pose,&desired);
        if (g_zone2_reference_status!=FUSION_TURN_START) {
            reference_fault(__LINE__);
            return;
        }
#endif
        if (!ChassisAuto_ReadStatus(&backend) || backend.active ||
            !ChassisAuto_Zone2Begin(ZONE2_RUN_ID,backend.session)) {
            fail(ZONE2_FAULT_BACKEND);
            return;
        }
        ChassisAuto_Zone2Read(&can);
        s_session=can.session;
        s_power_epoch=can.power_epoch;
        if (!Zone2NavSchedule_BeginLeg(&s_schedule,&pose.identity,s_session,now)) {
            fail(ZONE2_FAULT_PATH);
            return;
        }
#if APP_ZONE2_MISSION_ENABLE
        g_zone2_mission_trace.navigation[s_schedule.leg].start_ms=now;
        if(s_schedule.leg==2U || s_schedule.leg==5U)g_region_source_departure_nav_begin_ms=now_ms();
#endif
        g_zone2_phase=ZONE2_ZERO;
        return;
    }
#if APP_ZONE2_NAV_MOTION_ENABLE && !APP_ZONE2_MISSION_ENABLE
    /* Preparation readiness has no business total-duration deadline. */
#endif
    if (g_zone2_phase!=ZONE2_ZERO && g_zone2_phase!=ZONE2_STOP &&
        g_zone2_phase!=ZONE2_TRACK && g_zone2_phase!=ZONE2_SECTION_ZERO) return;
    if (can.session!=s_session || can.power_epoch!=s_power_epoch ||
        can.state==CHASSIS_AUTO_FAULT || can.state==CHASSIS_AUTO_CANCELLED || can.cause) {
        fail(ZONE2_FAULT_BACKEND);
        return;
    }
    /* A CAN-slot source veto can request STOP before the front end sees it. */
    if (g_zone2_phase!=ZONE2_STOP && (can.state==CHASSIS_AUTO_STOP ||
        can.state==CHASSIS_AUTO_SETTLE || can.state==CHASSIS_AUTO_DONE)) {

        g_zone2_phase=ZONE2_STOP;
    }
#if APP_ZONE2_NAV_MOTION_ENABLE
    if (can.ready && (g_zone2_phase==ZONE2_ZERO || g_zone2_phase==ZONE2_TRACK ||
        g_zone2_phase==ZONE2_SECTION_ZERO)) {
        float endpoint_error=0.0f;
        uint32_t endpoint_ready=0U,station_ready=0U;
#if !APP_ZONE2_MISSION_ENABLE
        uint32_t stalled=0U;
#endif
        if (!observed) {
            fail(ZONE2_FAULT_SOURCE);
            return;
        }
#if APP_ZONE2_MISSION_ENABLE
        observe_qr_edge(&pose);
        if(g_zone2_phase!=ZONE2_ZERO && approach_service(&pose,now)) {
            if(g_zone2_phase==ZONE2_STATION_WAIT)station_body_service(&can,&pose,&heading,observed,now);
            return;
        }
#endif
        if (g_zone2_phase!=ZONE2_ZERO) {
            int32_t duration=(int32_t)s_trajectory.sections[s_section].duration_ms;
            if ((int32_t)(pose.sample_ms-s_section_ms)>=duration ||
                (g_zone2_phase==ZONE2_SECTION_ZERO &&
                 s_trajectory.sections[s_section].span_count==1U &&
                 s_trajectory.spans[s_trajectory.sections[s_section].first_span].kind==2U)) {
                FusionMotionVector endpoint;
                if (!Zone2MotionReference_Sample(&s_trajectory,s_section,duration,&endpoint) ||
                    !section_error(&pose,&endpoint,&endpoint_error)) {
                    reference_fault(__LINE__);
                    return;
                }
                endpoint_ready=1U;
                station_ready=g_zone2_phase==ZONE2_SECTION_ZERO &&
                    s_trajectory.sections[s_section].terminal && endpoint_error<=1.0f;
#if !APP_ZONE2_MISSION_ENABLE
                /* Inside the endpoint band, wait at zero for standstill evidence. */
                if (endpoint_error<=1.0f) s_section_progress_started=0U;
                else stalled=section_stalled(&pose,endpoint_error);
            } else if (s_section_progress_started) {
                stalled=pose.now_ms-s_section_progress_ms>=ZONE2_SECTION_PROGRESS_MS;
#endif
            }
        }
        /* A station STOP has its own measured standstill check after the STOP ACK. */
        if ((g_zone2_phase==ZONE2_ZERO || endpoint_ready) && g_zone2_phase!=ZONE2_TRACK &&
             can.ack_generation && can.ack_mask==0x0FU && can.tx_complete_mask==0x0FU &&
             (station_ready || (can.zero_confirmed && quiet_since(&pose,&heading,can.zero_ack_ms)))) {
            if (g_zone2_phase==ZONE2_SECTION_ZERO) {
                if (can.ack_generation!=s_generation) {
                    fail(ZONE2_FAULT_BACKEND);
                    return;
                }
                if (endpoint_error>1.0f) {
#if !APP_ZONE2_MISSION_ENABLE
                    if (stalled) {
                        fail(ZONE2_FAULT_DEADLINE);
                        return;
                    }
#endif
                    s_generation=0U;
                    s_correction=(FusionMotionVector){0};s_zone2_heading_controller=(HeadingHoldController){0};
                    g_zone2_phase=ZONE2_TRACK;
                    motion_batch(&can,&pose);
                    return;
                }
                if (s_trajectory.sections[s_section].terminal) {
                    if (!ChassisAuto_RequestStop()) {
                        fail(ZONE2_FAULT_BACKEND);
                        return;
                    }
                    s_station_stop=1U;

                    g_zone2_phase=ZONE2_STOP;
                    return;
                }
                s_section++;
            }
            start_section(can.next_batch_ms);
#if !APP_ZONE2_MISSION_ENABLE
            stalled=0U;
#endif
        }
#if !APP_ZONE2_MISSION_ENABLE
        if (stalled) {
            fail(ZONE2_FAULT_DEADLINE);
        } else
#endif
        if (g_zone2_phase==ZONE2_TRACK) {
            motion_batch(&can,&pose);
        } else if (!submit_zero(&can)) {
            fail(ZONE2_FAULT_BACKEND);
        } else if (g_zone2_phase==ZONE2_SECTION_ZERO) {
            s_generation=can.ack_generation+1U;
        }
    }
#else
    if (g_zone2_phase==ZONE2_ZERO && can.ready) {
        if (!observed) {
            fail(ZONE2_FAULT_SOURCE);
            return;
        }
        if (can.ack_generation && can.ack_mask==0x0FU && can.zero_confirmed &&
            quiet_since(&pose,&heading,can.zero_ack_ms)) {
            if (!ChassisAuto_RequestStop()) {
                fail(ZONE2_FAULT_BACKEND);
                return;
            }

            g_zone2_phase=ZONE2_STOP;
        } else if (!ChassisAuto_Zone2Submit(ZONE2_RUN_ID,s_session,can.ack_generation+1U,s_zero)) {
            fail(ZONE2_FAULT_BACKEND);
            return;
        }
    }
#endif
    if (g_zone2_phase==ZONE2_STOP) {
#if APP_ZONE2_NAV_MOTION_ENABLE
        stop_snapshot(&g_zone2_stop_snapshot,&can,&pose,now,observed);
#endif
        if (can.state==CHASSIS_AUTO_DONE && can.result==1U &&
            can.ack_generation && can.wheel_quiet && current_map() &&
            observed && quiet_since(&pose,&heading,can.stop_ack_ms)) {
#if APP_ZONE2_NAV_MOTION_ENABLE
            advance_after_stop(&can,&pose,now);
#else
            g_zone2_stop_pose_ms=pose.sample_ms;
                    (void)ChassisAuto_Zone2Disarm();
            RadarZoneSwitch_Unlock();
            g_zone2_phase=ZONE2_SHADOW_DONE;
#endif
        } /* Otherwise keep waiting for actual stop evidence. */
    }
}

#if APP_ZONE2_POSE_TRACE_ENABLE
void AppZone2_Step(void)
{
    uint32_t now,terminal;

    s_trace_pose.source_ms=0U;
    s_trace_pose.valid=0U;
    zone2_step();
    if (g_zone2_pose_trace.state==ZONE2_TRACE_CAPTURE) {
        terminal=g_zone2_phase==ZONE2_DONE || g_zone2_phase==ZONE2_FAILED;
#if APP_ZONE2_MISSION_ENABLE
        terminal|=g_zone2_phase==ZONE2_MISSION_DONE;
#endif
        now=now_ms();
        trace_capture(now,terminal);
        if (terminal) Zone2NavSchedule_TraceFreeze(&s_schedule,now,(uint32_t)g_zone2_fault,
            (uint32_t)g_zone2_path_error,(uint8_t)g_zone2_phase);
    }
}
#endif
#endif
