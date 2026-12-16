#include "app_config.h"

#if APP_ZONE2_NAV_ENABLE
#include "app_zone2.h"
#include "app_can_diagnostics.h"
#include "app_odometry.h"
#include "app_serial_internal.h"
#include "boot_ready_link.h"
#include "buzzer.h"
#include "can.h"
#include "chassis_auto_test.h"
#include "freertos_hooks.h"
#include "heading_source.h"
#include "heading_controller.h"
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_NAV_MOTION_ENABLE
#include "hwt101.h"
#endif
#include "radar_zone_switch.h"
#if APP_ZONE2_RADAR_NAV_ENABLE
#include "radar_observer.h"
#endif
#include "safety.h"
extern volatile uint32_t g_vm_test_request;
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
#include "carrier_pwm.h"
#include "source_body_step.h"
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
#define ZONE2_DEG_TO_RAD 0.01745329251994329577f
#define ZONE2_SECTION_PROGRESS_MS 2000U
#define ZONE2_SECTION_PROGRESS_STEP 0.2f
#define ZONE2_SECTION_POSITION_MM 2.5f
#define ZONE2_LINE_ZERO_WHEEL_AGE_MS 130U
#define ZONE2_NEXT_TURN_CARRY_DEG 2.0f
#define ZONE2_RADAR_STATION_HEADING_DEG 1.0f
#define ZONE2_ROUGH_STATION_HEADING_DEG 1.5f
#define ZONE2_STATION_HANDOFF (APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_LOCAL_ASTAR && \
    APP_ZONE2_MISSION_ENABLE && !APP_ZONE2_CHASSIS_ONLY && !APP_MOTOR_OFFLINE_ONLY)
#define ZONE2_SECTION_HEADING_DEG (FUSION_MOTION_HEADING_TOLERANCE_DEG+FUSION_MOTION_HEADING_ROUNDOFF_DEG)
#if APP_ZONE2_MISSION_ENABLE
static float Zone2_StationHeadingTolerance(uint32_t station_kind)
{
    return station_kind == APP_ZONE2_STORAGE_BASE ? 1.5f : station_kind == APP_ZONE2_ROUGH ?
        ZONE2_ROUGH_STATION_HEADING_DEG : ZONE2_RADAR_STATION_HEADING_DEG;
}

#define ZONE2_TASK_DISPLAY_ATTEMPTS 2U
#define STATION_CORRECTION_MAX_RPM 7U
#define STATION_STEP_MM 30.0f
#define STATION_COARSE_STEP_MM 120.0f
#define STACK_VISION_AGE_MS 500U
#define STACK_VISION_LOSS_MS 2000U
#define STATION_MIN_TRANSLATION_MM 0.25f
#define STATION_STEP_DEG 10.0f
#define SOURCE_YAW_STEP_DEG 20.0f
#define SOURCE_YAW_READY_DEG 2.0f
#define SOURCE_YAW_MAX_DEG_S 20.0f
#define SOURCE_YAW_WHEEL_MAX_RPM 19U
#define SOURCE_X_BIAS_MM 5.0f /* V11 OA only. OP uses the calibrated native target. */
#define SOURCE_VISION_APPROACH_ADVANCE_MM 10.0f
#define STATION_CORRECTION_SPEED_SCALE 0.6667f
#define STATION_STOP_MM 0.20f
#define STATION_STOP_DEG 0.15f
#define STATION_SWEEP_RESERVE_MM 10.0f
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
    .acceleration_hint_mm_s2=2500.0f, .cross_gain_s=1.0f,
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
static uint32_t s_line_zero_ack_ms, s_line_zero_pending;
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_LOCAL_ASTAR && !APP_MOTOR_OFFLINE_ONLY
enum { STATION_TRIM_ENTRY, STATION_TRIM_ZERO, STATION_TRIM_YAW, STATION_TRIM_SETTLED };
static uint32_t s_station_trim_phase;
#endif
static uint8_t s_second_turn_released;
static uint8_t s_rolling_turn_tail;
static uint32_t s_endpoint_recovery;
volatile uint32_t g_zone2_endpoint_recovery_count,g_zone2_endpoint_recovery_ms;
static HeadingHoldController s_zone2_heading_controller;
static float s_live_map_heading_deg,s_live_map_yaw_rate_dps,s_odom_map_heading_deg;
static uint32_t s_live_heading_angle_ms,s_live_heading_rate_ms;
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
static uint32_t s_startup_axes_started;
#if APP_ZONE2_RADAR_NAV_ENABLE
static uint8_t s_radar_configured,s_radar_stow_requested;
#endif
volatile uint32_t g_boot_main_init_done=0U,g_boot_app_init_done=0U,g_boot_app_selftests_skipped=0U;
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_NAV_MOTION_ENABLE
volatile uint32_t g_boot_hwt_cal_state=0U; /* 0 wait, 1 calibrating, 2 calibrated/ready, 4 platform fault */
static uint32_t s_boot_hwt_module_cal_done;
#endif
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
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_NAV_MOTION_ENABLE
    if(g_boot_hwt_cal_state!=2U || !g_hwt_bias_ready)return;
#endif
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

#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_NAV_MOTION_ENABLE
static uint32_t BootReady_HwtCalibrationStep(uint32_t selected)
{
    if(g_boot_hwt_cal_state==4U)return 0U;
    if(g_boot_hwt_cal_state==2U)
        return (selected==1U || selected==2U) && g_safety_ready && g_can_test_result==1U &&
            !g_safety_fault && !g_rtos_fault && !g_can_ctrl_fault_latched;
    if(g_boot_hwt_cal_state==0U) {
        if(g_safety_fault || g_rtos_fault || g_can_ctrl_fault_latched ||
           g_can_test_result>1U || g_vm_test_request) {
            g_boot_hwt_cal_state=4U;
            return 0U;
        }
        if(App_HeadingSourceCalibrationReused()) {
            /* Warm reset: reuse cold-boot calibration, no 0x48 and no stillness wait. */
            s_boot_hwt_module_cal_done=1U;
            g_boot_hwt_cal_state=1U;
        } else {
            /* Cold power-on: start HWT101 0x48 auto zero-bias before ready. */
            if(xTaskGetTickCount()<pdMS_TO_TICKS(500U))return 0U;
            if(!g_safety_ready || g_can_test_result!=1U || g_hwt_valid_mask!=3U ||
               g_hwt_angle_age_ms>60U || g_hwt_rate_age_ms>60U ||
               g_hwt_version_state!=0U)return 0U;
            g_hwt_cal_request=3U;
            g_boot_hwt_cal_state=1U;
            return 0U;
        }
    }
    if(g_boot_hwt_cal_state==1U) {
        if(!s_boot_hwt_module_cal_done) {
            if(g_hwt_cal_result==1U && g_hwt_cal_state==8U && g_hwt_cal_mode==2U &&
               g_hwt_cal_start_tx_result==1U && g_hwt_cal_end_tx_result==1U) {
                s_boot_hwt_module_cal_done=1U;
            } else if(g_hwt_cal_result==2U || g_hwt_cal_result==9U || g_hwt_cal_state==9U) {
                /* Keep original fallback: terminal failure must not hang startup. */
                s_boot_hwt_module_cal_done=1U;
            } else return 0U;
        }
        if(!g_hwt_bias_ready || g_hwt_version_result!=1U)return 0U;
        g_boot_hwt_cal_state=2U;
    }
    return (selected==1U || selected==2U) && g_safety_ready && g_can_test_result==1U &&
        !g_safety_fault && !g_rtos_fault && !g_can_ctrl_fault_latched;
}
#endif

void BootReady_BeepStep(void)
{
    uint32_t selected=g_radar_zone_ready?g_radar_zone_selected:0U;
    g_boot_main_init_done=1U;
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_NAV_MOTION_ENABLE
    if(!BootReady_HwtCalibrationStep(selected))return;
#endif
    if(selected!=s_boot_ready_zone) {
        s_boot_ready_zone=selected;s_boot_zone_epoch++;
        if(!s_boot_zone_epoch)s_boot_zone_epoch=1U;
        g_boot_app_init_done=0U;s_boot_beeped=0U;
        s_boot_last_sequence=0U;s_boot_rx_length=0U;
    }
#if APP_ZONE2_CHASSIS_ONLY
    g_boot_app_init_done=(selected==1U || selected==2U) && g_safety_ready &&
        g_can_test_result==1U && !g_safety_fault && !g_rtos_fault && !g_can_ctrl_fault_latched;
#else
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_NAV_MOTION_ENABLE
    if(g_boot_hwt_cal_state==2U && g_hwt_bias_ready)
        BootReady_LinkPoll((uint32_t)xTaskGetTickCount());
#else
    BootReady_LinkPoll((uint32_t)xTaskGetTickCount());
#endif
#endif
    if(g_boot_app_init_done && !s_boot_beeped){Buzzer_Start(1U);s_boot_beeped=1U;}
}
volatile Zone2Phase g_zone2_phase;
volatile Zone2Fault g_zone2_fault;
volatile uint32_t g_zone2_reference_fault_line;
volatile uint32_t g_zone2_first_fault_reason,g_zone2_first_fault_ms,g_zone2_first_fault_path_error;
volatile Zone2NavPathResult g_zone2_path_error;
volatile uint32_t g_zone2_reference_status, g_zone2_stop_pose_ms;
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
#if APP_ZONE2_RADAR_NAV_ENABLE
static uint8_t s_qr_retried;
static uint32_t s_qr_window_open,s_qr_window_ms;
volatile uint32_t g_zone2_qr_cross_ms[2];
volatile float g_zone2_qr_cross_y_mm[2],g_zone2_qr_cross_speed_mm_s[2];
#endif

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

typedef enum { STATION_BODY_IDLE,STATION_BODY_ZERO,STATION_BODY_TRACK,STATION_BODY_FINAL_ZERO } StationBodyPhase;
static struct {
    StationBodyPhase phase;
    FusionPoint anchor,target;
    float nominal_yaw,target_yaw;
    uint32_t restoring,started_ms,ready_ms,zero_generation;
    uint32_t stream,closing,observed_ms;
    int16_t last_raw[4];
    volatile uint32_t heading_ready;
    uint32_t source_yaw_correction;
} s_station_body;
#if APP_ZONE2_RADAR_NAV_ENABLE
static struct {
    uint32_t tick,session,ticket,yaw_only,vision_ms;
    int32_t right_decimm,forward_decimm,yaw_centideg;
    int16_t command_raw[4],measured_decirpm[4];
} s_station_sample;
#endif
static struct {
 uint32_t ticket,vision_run,vision_pose,vision_sequence,observation_ms,translation_epoch;
 uint32_t anchor_sequence,request_ms;FusionPoint aligned;
    uint32_t source_side_departure;
    uint32_t visual_heading;
    float visual_offset_deg;
} s_station_fixed;
static struct {
    FusionPoint target;
    uint32_t run,pose,frame,observed_ms,stopped_ms,arrived,coarse_ready;
} s_stack_alignment;
static uint32_t s_station_xy_steps,s_station_xy_grade;
typedef struct {
    float distance_mm,step_deg,reserve_mm,stop_mm,stop_deg;
} StationXYGrade;
/* Active geometry and stop parameters from V5.14.23. */
static const StationXYGrade s_station_xy_grades[]={
    {STATION_COARSE_STEP_MM,20.0f,30.0f,3.0f,0.5f},
    {STATION_STEP_MM,8.0f,10.0f,1.0f,0.25f},
    {5.0f,2.0f,10.0f,0.2f,0.15f}
};
static float station_xy_reserve(void)
{
    const float reserve=s_station_xy_grades[s_station_xy_grade].reserve_mm;
    return s_mission.station.kind==APP_ZONE2_STORAGE_STACK?
        fminf(reserve,STATION_SWEEP_RESERVE_MM):reserve;
}
/* Current or most recent blocked correction: 1 yaw, 2 XY. */
volatile uint32_t g_storage_blocked_axis,g_storage_short_steps,g_storage_clearance_passes;
static uint32_t s_station_translation_epoch;
static uint32_t s_station_incoming;
#if APP_ZONE2_NAV_MOTION_ENABLE
static uint32_t s_station_departure_pending;
#endif
volatile uint32_t g_zone2_preparation_ms;
volatile float g_zone2_station_remaining_mm;
volatile uint32_t g_zone2_approach_ms,g_zone2_vision_handoff_ms,g_zone2_vision_handoff_session;
static uint32_t offer_station(uint32_t now,const FusionObservation *pose,uint32_t index,uint32_t early);
static uint32_t approach_service(const FusionObservation *pose,uint32_t now);
typedef struct {
    uint32_t pose,frame,observed_ms,request,direction,pending;
    float amount,right_mm,turn_deg;
} StationVision;
#define STATION_VISION_XY 8U
#include "hwt101.h"
extern volatile int32_t v9_cmd[4];
#include "v9_map.inc"
/* Per visit, not per observation pose. Times are MCU ticks in ms. */
typedef struct {
 uint32_t ticket,prepare_ms,arrival_ms,first[PX_LIMIT],post_rx_ms,post_valid_ms;
 uint32_t deadline_ms,release_ms,result,clearance_rejects,session_rejects,refused,submitted;
 int32_t du_mpx,dv_mpx,yaw_mdeg;
} PixelTrace;
volatile PixelTrace g_pixel_trace[6];
static volatile PixelTrace *pixel_trace=g_pixel_trace;
static uint32_t pixel_started,pixel_expired,pixel_safe,pixel_reject_start;
/* Keep the original arrival trace and its 80-byte layout intact. */
volatile uint32_t g_pixel_ready_ms[6];
static uint32_t pixel_clock_ms;
static volatile uint32_t pixel_clock_running;
static float pixel_turn;
void Pixel_Record(uint32_t ticket,uint32_t event,uint32_t tick)
{
 if(!ticket || ticket!=pixel_trace->ticket || event>=PX_LIMIT)return;
 if(!pixel_trace->first[event])pixel_trace->first[event]=tick;
 if(event==PX_LOCK){pixel_trace->result=1;pixel_trace->release_ms=tick;}
 if(!pixel_started || pixel_trace->result)return;
 if(event==PX_RX && !pixel_trace->post_rx_ms)pixel_trace->post_rx_ms=tick;
 if(event==PX_VALID && (int32_t)(v9_observation.stamp-pixel_trace->arrival_ms)>0){
  if(!pixel_trace->post_valid_ms)pixel_trace->post_valid_ms=tick;
  pixel_trace->du_mpx=v9_observation.ex;pixel_trace->dv_mpx=v9_observation.ey;
 }
}
static void pixel_arrival(uint32_t now)
{
 if(pixel_started)return;
 pixel_trace->arrival_ms=now;pixel_started=1U;
 pixel_reject_start=g_source_align_rejected;
}
static uint32_t pixel_due(uint32_t now)
{
 return pixel_clock_running && !pixel_trace->result && now-pixel_clock_ms>=5000U;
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

static uint32_t station_age_limit(void)
{
    if(v9_observation.legacy)return s_mission.station.kind==APP_ZONE2_SOURCE?200U:(s_mission.station.kind==APP_ZONE2_STORAGE_STACK?500U:160U);
    return APP_ZONE2_XY_VISION_AGE_MS;
}
static uint32_t station_observation_fresh(uint32_t observed_ms,uint32_t now)
{
    return pixel_clock_running && (int32_t)(observed_ms-pixel_clock_ms)>0 &&
        (int32_t)(observed_ms-s_station_body.ready_ms)>0 &&
        (int32_t)(now-observed_ms)>=0 && now-observed_ms<=station_age_limit();
}

#include "ring102.inc"
static uint32_t station_vision_stream(uint32_t ticket,uint32_t pose,uint32_t frame,
    uint32_t observed_ms,uint32_t request,uint32_t direction,float amount,float right_mm,float turn_deg)
{
    uint32_t accepted=0U,now=now_ms();
    taskENTER_CRITICAL();
    if (ticket && ticket==s_mission.station.ticket &&
        (g_zone2_phase==ZONE2_STATION_WAIT && !s_station_incoming) &&
        !s_mission.station_result && pose && frame &&
        (s_mission.station.kind!=APP_ZONE2_SOURCE || s_station_body.heading_ready || (request==7U && s_station_body.stream &&
          s_station_body.phase==STATION_BODY_TRACK) || (request==STATION_VISION_XY &&
         s_mission.station.kind!=APP_ZONE2_STORAGE_STACK)) &&
        station_observation_fresh(observed_ms,now) &&
        !pixel_due(now) && !pixel_expired && !pixel_trace->result &&
        (!s_station_body.closing || s_station_body.phase==STATION_BODY_TRACK) &&
        /* The source vision protocol supplies a circular target, with no yaw cue. */
        (request==2U || request==STATION_VISION_XY || request==7U) &&
        (pose!=s_station_vision_last_pose || (int32_t)(frame-s_station_vision_last_frame)>0)) {
        const uint32_t idle_close=request==7U && s_station_body.phase==STATION_BODY_IDLE;
        const uint32_t same_pose=pose==s_station_vision_last_pose;
        s_station_vision_last_pose=pose;
        s_station_vision_last_frame=frame;
        if(request==STATION_VISION_XY && (!v9_observation.valid ||
           (v9_observation.legacy && s_mission.station.kind==APP_ZONE2_SOURCE &&
            hypotf(amount,right_mm)<STATION_MIN_TRANSLATION_MM && turn_deg==0.0f))) {
            g_zone2_vision_subresolution_count++;
            /* Keep queued work only within its original observation pose. */
            if(!same_pose)s_station_vision.pending=0U;
        } else {
            s_station_vision=(StationVision){pose,frame,observed_ms,request,direction,
                !idle_close,amount,right_mm,turn_deg};
            /* Save the accepted stopped frame for departure, without a second approval. */
            if(idle_close && s_mission.station.kind==APP_ZONE2_SOURCE){
                AppMapPose map;
                AppOdometry_ReadMap(&map);
                s_station_fixed.ticket=ticket;s_station_fixed.vision_run=ticket;
                s_station_fixed.vision_pose=pose;s_station_fixed.vision_sequence=frame;
                s_station_fixed.observation_ms=observed_ms;
                s_station_fixed.translation_epoch=s_station_translation_epoch;
                s_station_fixed.aligned=(FusionPoint){map.pose.x_mm,map.pose.y_mm};
            }
            accepted=idle_close?2U:1U;
        }
    }
    taskEXIT_CRITICAL();
    return accepted;
}

uint32_t SourceBodyStep_Stream(uint32_t ticket,uint32_t pose,uint32_t frame,
    uint32_t observed_ms,uint32_t request,uint32_t direction,float amount)
{
    return station_vision_stream(ticket,pose,frame,observed_ms,request,direction,amount,0.0f,0.0f);
}

uint32_t SourceBodyStep_StreamXY(uint32_t ticket,uint32_t pose,uint32_t frame,
    uint32_t observed_ms,float right_mm,float forward_mm)
{
    return station_vision_stream(ticket,pose,frame,observed_ms,STATION_VISION_XY,0U,forward_mm,right_mm,0.0f);
}
uint32_t SourceBodyStep_StreamStack(uint32_t ticket,uint32_t pose,uint32_t frame,
    uint32_t observed_ms,float right_mm,float forward_mm,float turn_deg)
{
    if(s_mission.station.kind==APP_ZONE2_SOURCE)return 0U;
    return station_vision_stream(ticket,pose,frame,observed_ms,STATION_VISION_XY,0U,
        forward_mm,right_mm,turn_deg);
}

/* Pair the authorized stream request with its O91 data before either can change. */
static V9Speed v9_selected;
static StationVision station_vision_take(void)
{
    StationVision v;
    taskENTER_CRITICAL();
    v=s_station_vision;s_station_vision.pending=0U;
    if(v.pending){
        v9_selected=v9_observation;
        if(v9_cancel || !v9_selected.valid || v9_selected.run!=s_mission.station.ticket ||
           v9_selected.mode!=s_mission.station.kind || v9_selected.pose!=v.pose ||
           v9_selected.seq!=v.frame || v9_selected.stamp!=v.observed_ms)v.pending=0U;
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

#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_MISSION_ENABLE
void AppZone2_StatusTelemetry(void)
{
    static uint32_t last_ms;
    const uint32_t now=now_ms();
    uint32_t phase,schedule,zone,leg,section=0U,fault,path,line,can_state,can_cause;
    uint32_t sequence,start,goal,status,pose_valid=0U,sample_ms=0U;
    int32_t x=0,y=0,yaw=0;
    char frame[160];
    int length;
    if(now-last_ms<100U)return;
    last_ms=now;

    /* Task A reads a short snapshot. Formatting and TX run outside the critical section. */
    taskENTER_CRITICAL();
    phase=g_zone2_phase;
    schedule=s_schedule.phase;
    zone=s_zone_locked?s_zone_locked:s_schedule.start_id;
    leg=s_schedule.leg;
#if APP_ZONE2_NAV_MOTION_ENABLE
    section=s_section;
#endif
    fault=g_zone2_fault;
    path=fault?g_zone2_path_error:s_schedule.error;
    line=g_zone2_reference_fault_line;
    can_state=g_chassis_auto_state;
    can_cause=g_chassis_auto_cause;
    sequence=s_schedule.path.request_sequence;
    start=s_schedule.path.start;
    goal=s_schedule.path.goal;
    status=s_schedule.path.status;
#if APP_ZONE2_POSE_TRACE_ENABLE
    if(g_zone2_pose_trace.count) {
        const Zone2PoseTraceRecord record=g_zone2_pose_trace.records[g_zone2_pose_trace.count-1U];
        sample_ms=record.source_ms;
        if((record.meta&ZONE2_TRACE_VALID) && now_ms()-sample_ms<=ZONE2_POSE_MS) {
            pose_valid=1U;
            x=record.x_decimm;
            y=record.y_decimm;
            yaw=record.yaw_centideg;
        }
    }
#endif
    taskEXIT_CRITICAL();

    {
        static uint32_t sent_tick,sent_ms;
        uint32_t tick,session,ticket,yaw_only,vision_ms;
        int32_t right,forward,error;
        int16_t command[4],feedback[4];
        taskENTER_CRITICAL();
        tick=s_station_sample.tick;
        session=s_station_sample.session;
        ticket=s_station_sample.ticket;
        yaw_only=s_station_sample.yaw_only;
        vision_ms=s_station_sample.vision_ms;
        right=s_station_sample.right_decimm;
        forward=s_station_sample.forward_decimm;
        error=s_station_sample.yaw_centideg;
        memcpy(command,s_station_sample.command_raw,sizeof(command));
        memcpy(feedback,s_station_sample.measured_decirpm,sizeof(feedback));
        taskEXIT_CRITICAL();
        if(tick && tick!=sent_tick && now-sent_ms>=200U) {
            length=snprintf(frame,sizeof(frame),
                "SA1,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
                (unsigned long)tick,(unsigned long)session,(unsigned long)ticket,
                (unsigned long)yaw_only,(unsigned long)vision_ms,
                (long)right,(long)forward,(long)error,
                command[0],command[1],command[2],command[3],
                feedback[0],feedback[1],feedback[2],feedback[3]);
            if(length>0 && (uint32_t)length<sizeof(frame) && App_DebugSendString(frame)) {
                sent_tick=tick;sent_ms=now;return;
            }
        }
    }

    length=snprintf(frame,sizeof(frame),
        "Z2,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld\r\n",
        (unsigned long)now,(unsigned long)zone,(unsigned long)phase,(unsigned long)schedule,
        (unsigned long)leg,(unsigned long)section,(unsigned long)fault,(unsigned long)path,
        (unsigned long)line,(unsigned long)can_state,(unsigned long)can_cause,
        (unsigned long)sequence,(unsigned long)start,(unsigned long)goal,(unsigned long)status,
        (unsigned long)pose_valid,(unsigned long)sample_ms,(long)x,(long)y,(long)yaw);
    if(length>0 && (uint32_t)length<sizeof(frame))(void)App_DebugSendString(frame);
}
#endif

static uint32_t newer(uint32_t stamp,uint32_t anchor)
{
    return (int32_t)(stamp-anchor)>0;
}


#if APP_ZONE2_MISSION_ENABLE
extern TaskHandle_t g_zone2_display_task;

void AppZone2_OfferTaskCode(const char *code,uint32_t first_ms,uint32_t last_ms)
{
    uint32_t queued=0U;
    if (!FieldMap_TaskCodeValid(code) || (int32_t)(last_ms-first_ms)<0) return;
    taskENTER_CRITICAL();
#if APP_ZONE2_RADAR_NAV_ENABLE
    /* Use the first received byte so a queued pre-window frame cannot qualify. */
    if (!s_qr_window_open || (int32_t)(first_ms-s_qr_window_ms)<0) {
        taskEXIT_CRITICAL();
        return;
    }
#endif
    if (!s_mission.task_code[0]) {
        memcpy(s_mission.task_code,code,sizeof(s_mission.task_code));
#if APP_ZONE2_RADAR_NAV_ENABLE
        g_zone2_mission_trace.scan_end_ms=last_ms;
#endif
        s_mission.display_pending=ZONE2_TASK_DISPLAY_ATTEMPTS;
        queued=1U;
    }
    taskEXIT_CRITICAL();
    if (queued && g_zone2_display_task) xTaskNotifyGive(g_zone2_display_task);
}

#if APP_ZONE2_MISSION_ENABLE && !APP_ZONE2_CHASSIS_ONLY && !APP_MOTOR_OFFLINE_ONLY
void AppZone2_WatchdogSample(WatchdogStationSample *sample)
{
    sample->zone_phase=g_zone2_phase;
    sample->completed_legs=g_zone2_completed_legs;
#if APP_ZONE2_NAV_MOTION_ENABLE
    sample->section=s_section;
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_LOCAL_ASTAR
    sample->trim_phase=s_station_trim_phase;
#endif
#endif
    sample->station_body=s_station_body.phase;
    sample->station_ticket=s_mission.station.ticket;
    sample->station_kind=s_mission.station.kind;
    sample->first_nav_fault=g_zone2_first_fault_reason;
    sample->first_nav_tick=g_zone2_first_fault_ms;
    sample->first_path_error=g_zone2_first_fault_path_error;
}
#endif

#include "v9_panel.inc"
void AppZone2_DisplayTaskCode(void)
{
    char code[16]={0};
    uint32_t result_pending,picks,places;
    static uint32_t screen_cleared;
    if(!screen_cleared) {
        if(Screen_ClearMission()!=SCREEN_OK) return;
        screen_cleared=1U;
    }
    V9_Screen();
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

uint32_t V9_HwtReady(void){
 if(v9_observation.legacy){
 return fabsf(remainderf(s_station_body.nominal_yaw-s_live_map_heading_deg,360.0f))<=1.0f;
 }
 return (!RingStation() || RingConfirmed()) && fabsf(RingHeadingError(s_live_map_heading_deg))<=1.0f;
}

uint32_t AppZone2_SourceHeadingReady(void)
{
    return s_mission.station.kind==APP_ZONE2_SOURCE &&
        s_station_body.heading_ready;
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
            APP_ZONE2_STATION_ACTION_COMPLETE_UNVERIFIED;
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

uint32_t AppZone2_StationVisualAligned(uint32_t ticket,uint32_t vision_run,
 uint32_t vision_pose,uint32_t vision_sequence,uint32_t observation_ms)
{
 AppMapPose map;AppHeadingSource heading;
 uint32_t accepted=0U,now;
 AppOdometry_ReadMap(&map);
 if(!App_HeadingSourceRead(&heading))return 0U;
 now=now_ms();
 taskENTER_CRITICAL();
 if(g_zone2_phase==ZONE2_STATION_WAIT && ticket && ticket==s_mission.station.ticket &&
    !s_mission.station_result &&
    (s_mission.station.kind!=APP_ZONE2_ROUGH || !s_station_fixed.anchor_sequence) &&
    s_mission.station.kind!=APP_ZONE2_SOURCE &&
    !s_station_incoming && !pixel_due(now) && !pixel_expired && vision_run && vision_pose && vision_sequence &&
    station_observation_fresh(observation_ms,now) &&
    !SourceBodyStep_Busy() && !g_source_body_step_request &&
    map.run_id==s_schedule.run_id && map.start_id==s_schedule.start_id &&
    map.state==APP_MAP_TRACKING && map.based && map.pose.valid && !map.pose.local_origin &&
    !map.pose.continuity_lost && !map.pose.reasons && now-map.pose.sample_ms<=ZONE2_POSE_MS &&
    fabsf(heading.rate_dps)<=s_config.stop_omega_deg_s &&
    v9_observation.lock && v9_observation.run==ticket && v9_observation.seq==vision_sequence &&
    v9_observation.pose==vision_pose && !v9_cancel &&
    (int32_t)(observation_ms-s_station_body.ready_ms)>0 &&
    (v9_observation.legacy ?
      (!v9_observation.hwt || fabsf(remainderf(heading.yaw_deg+map.heading_offset_deg-s_station_body.nominal_yaw,360.0f))<=1.0f) :
      ((!RingStation() || (RingConfirmed() && heading.healthy &&
        App_HeadingFrameAge(&heading,now,1U)<ODOM_YAW_MAX_AGE_MS)) &&
        fabsf(RingHeadingError(heading.yaw_deg+map.heading_offset_deg))<=1.0f))) {
  s_station_fixed.ticket=ticket;s_station_fixed.vision_run=vision_run;
  s_station_fixed.vision_pose=vision_pose;s_station_fixed.vision_sequence=vision_sequence;
  s_station_fixed.observation_ms=observation_ms;s_station_fixed.translation_epoch=s_station_translation_epoch;
  if(v9_observation.legacy){
  /* O92 lock with hwt=0 has a measured three-point line. The route
   * supplies -90 deg at rough and 180 deg at either storage visit. */
  s_station_fixed.visual_heading=!v9_observation.hwt && heading.healthy &&
      App_HeadingFrameAge(&heading,now,1U)<ODOM_YAW_MAX_AGE_MS;
  s_station_fixed.visual_offset_deg=s_station_fixed.visual_heading?
      remainderf(s_station_body.nominal_yaw-heading.yaw_deg,360.0f):0.0f;
  }else{
  /* XY = surveyed station anchor at R2 lock. Preserve measured residual
   * and any subsequent HWT rotation until the quiet map rebase. */
  s_station_fixed.visual_heading=RingStation();
  s_station_fixed.visual_offset_deg=RingStation()?
      remainderf(map.heading_offset_deg+s_station_body.nominal_yaw-ring_ref.target,360.0f):0.0f;
  }
  s_station_fixed.aligned=(FusionPoint){map.pose.x_mm,map.pose.y_mm};accepted=1U;
 }
 taskEXIT_CRITICAL();return accepted;
}
uint32_t AppZone2_RoughAnchorReady(uint32_t ticket)
{
 AppMapStationAnchor anchor;
 if(!ticket || ticket!=s_station_fixed.ticket || !s_station_fixed.anchor_sequence)return 0U;
 AppOdometry_ReadStationAnchor(&anchor);
 return anchor.sequence==s_station_fixed.anchor_sequence && anchor.ticket==ticket && anchor.state==3U;
}
extern volatile uint32_t g_low_wheel_hold_ready,g_low_wheel_hold_stage,g_low_wheel_hold_request;

static uint32_t station_complete(uint32_t ticket,uint32_t success,uint32_t source_side)
{
    uint32_t accepted=0U;
    taskENTER_CRITICAL();
    if (g_zone2_phase==ZONE2_STATION_WAIT && ticket && ticket==s_mission.station.ticket &&
        !s_mission.station_result && success<=1U &&
        (!source_side || s_mission.station.kind==APP_ZONE2_SOURCE) &&
#if APP_ZONE2_UNVERIFIED_TRIAL_ENABLE
        !(success && (s_mission.station.kind==APP_ZONE2_STORAGE_BASE ||
                     s_mission.station.kind==APP_ZONE2_STORAGE_STACK)) &&
#endif
        (!success || (s_mission.receipt_count==station_receipts(s_mission.station.kind) &&
            !SourceBodyStep_Busy() && !g_source_body_step_request))) {
        s_station_fixed.source_side_departure=source_side;
        s_mission.station_result=success?1U:2U;
        s_mission.station_result_ms=now_ms();
        accepted=1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

uint32_t AppZone2_StationComplete(uint32_t ticket,uint32_t success)
{
    return station_complete(ticket,success,0U);
}

uint32_t AppZone2_SourceSideComplete(uint32_t ticket)
{
    return station_complete(ticket,1U,1U);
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
 if (!APP_ZONE2_CHASSIS_ONLY) parallel=RegionDispatch_HealthSnapshot(region);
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
#if APP_ZONE2_MISSION_ENABLE && !APP_ZONE2_CHASSIS_ONLY && !APP_MOTOR_OFFLINE_ONLY
  Watchdog_RecordNavHealth(g_zone2_health_first);
#endif
 }
 taskEXIT_CRITICAL();
 return mask==0U;
}

static void stop_failed_navigation(void)
{
    if (!s_primed) return;
#if APP_ZONE2_MISSION_ENABLE
    /* Keep real wheel polling while the arm still owns the common VM.
     * Active navigation must use the existing STOP path. */
    if (!APP_ZONE2_CHASSIS_ONLY && !g_chassis_auto_active && g_startup_axes_vm_request &&
        (g_chassis_auto_state==CHASSIS_AUTO_IDLE || g_chassis_auto_state==CHASSIS_AUTO_DONE) &&
        !g_chassis_auto_cut_vm && !g_safety_fault && !g_rtos_fault && !g_can_ctrl_fault_latched)
        return;
#endif
    if (ChassisAuto_Zone2Disarm()) s_primed=0U;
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
    if (!APP_ZONE2_CHASSIS_ONLY) {
        (void)RegionDispatch_StopActive();
#if APP_ZONE2_RADAR_NAV_ENABLE
        if (s_startup_axes_started && g_startup_axes_state>=1U && g_startup_axes_state<=3U)
            StartupAxes_Cancel();
#endif
    }
    g_zone2_mission_trace.failure_ms=now_ms();
#if APP_ZONE2_RADAR_NAV_ENABLE
    s_qr_window_open=0U;
#endif
    g_zone2_phase=ZONE2_FAILED;
    taskEXIT_CRITICAL();
#endif
    g_zone2_fault=reason;
    g_zone2_path_error=s_schedule.error;
#if APP_ZONE2_RADAR_NAV_ENABLE
    if(s_schedule.phase==ZONE2_SCHEDULE_IDLE && s_radar_configured)RadarObserver_Cancel();
#endif
    Zone2NavSchedule_Abort(&s_schedule);
    g_zone2_phase=ZONE2_FAILED;
    stop_failed_navigation();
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

static uint32_t current_map(void)
{
    return Zone2NavSchedule_MapCurrent(&s_schedule);
}

typedef enum {
    ZONE2_POSE_OK, ZONE2_POSE_CAN, ZONE2_POSE_MAP,
    ZONE2_POSE_MAP_AGE, ZONE2_POSE_HEADING, ZONE2_POSE_WHEEL
} Zone2PoseRejection;

#if APP_ZONE2_MISSION_ENABLE
volatile struct {
    uint32_t ms, leg, app_phase, schedule_phase, pose_rejection, can_guard_ready, path_error;
#if APP_ZONE2_RADAR_NAV_ENABLE
    uint32_t last_reply_sequence, last_reply_start, last_reply_goal, last_reply_status;
    uint32_t path_retries;
#endif
} g_zone2_departure_prepare;
#endif

static Zone2PoseRejection sources(const ChassisZone2CanStatus *can,uint32_t *now,
    AppMapPose *map,AppHeadingSource *heading)
{
    AppOdometry_ReadMap(map);
    if (!App_HeadingSourceRead(heading)) return ZONE2_POSE_HEADING;
    *now=now_ms();
    if (can->run_id!=ZONE2_RUN_ID || !can->power_epoch || !can->feedback_ready ||
        (s_power_epoch && can->power_epoch!=s_power_epoch)) return ZONE2_POSE_CAN;
    if (map->run_id!=ZONE2_RUN_ID || map->start_id!=s_zone_locked ||
        map->map_version!=VEHICLE_MAP_VERSION || map->state!=APP_MAP_TRACKING ||
        !map->based || !map->pose.valid || map->pose.local_origin ||
        map->pose.continuity_lost || map->pose.reasons) return ZONE2_POSE_MAP;
    if (*now-map->pose.sample_ms>ZONE2_POSE_MS) return ZONE2_POSE_MAP_AGE;
    if (!heading->healthy ||
        App_HeadingFrameAge(heading,*now,1U)>=ODOM_YAW_MAX_AGE_MS ||
        App_HeadingFrameAge(heading,*now,2U)>=ODOM_YAW_MAX_AGE_MS ||
        !(fabsf(heading->rate_dps)<=360.0f)) return ZONE2_POSE_HEADING;
    return ZONE2_POSE_OK;
}

static Zone2PoseRejection observation(const ChassisZone2CanStatus *can,uint32_t now,
    FusionObservation *o,AppHeadingSource *heading)
{
    AppMapPose map;
    ChassisWheelSpeeds wheels;
    ChassisBodyVelocity body;
    float driver_rpm[4], c, s;
    uint32_t i;
    Zone2PoseRejection rejection;

    rejection=sources(can,&now,&map,heading);
#if APP_ZONE2_POSE_TRACE_ENABLE
    s_trace_pose.source_ms=map.pose.sample_ms;
#endif
    if (rejection!=ZONE2_POSE_OK) return rejection;
    for (i=0U;i<4U;i++) driver_rpm[i]=0.1f*(float)can->wheel_decirpm[i];
    if (!Chassis_DriverFeedbackToLogical(driver_rpm,can->position_mask,&wheels) ||
        !Chassis_Forward(&g_chassis_geometry,&wheels,&body)) return ZONE2_POSE_WHEEL;
    c=cosf(map.pose.heading_deg*ZONE2_DEG_TO_RAD);
    s=sinf(map.pose.heading_deg*ZONE2_DEG_TO_RAD);
    *o=(FusionObservation){0};
    if (s_schedule.plan.valid) o->identity=s_schedule.plan.input.identity;
    else o->identity=(FusionIdentity){ZONE2_RUN_ID,s_zone_locked,
        VEHICLE_MAP_VERSION,s_schedule.layout_id,0U,0U};
    o->position=(FusionPoint){map.pose.x_mm,map.pose.y_mm};
    o->heading_deg=map.pose.heading_deg;
#if APP_ZONE2_NAV_MOTION_ENABLE
    s_live_map_heading_deg=remainderf(heading->yaw_deg+map.heading_offset_deg,360.0f);
    s_live_map_yaw_rate_dps=heading->rate_dps;
    s_live_heading_angle_ms=heading->angle_ms;
    s_live_heading_rate_ms=heading->rate_ms;
    s_odom_map_heading_deg=map.pose.heading_deg;
#endif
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
    return ZONE2_POSE_OK;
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

#if APP_ZONE2_NAV_MOTION_ENABLE
static void start_section(uint32_t batch_ms)
{
    s_section_ms=batch_ms;
    s_second_turn_released=0U;
    s_rolling_turn_tail=0U;
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_LOCAL_ASTAR && !APP_MOTOR_OFFLINE_ONLY
    s_station_trim_phase=STATION_TRIM_ENTRY;
#endif
    if(s_endpoint_recovery)s_section_ms-=s_trajectory.sections[s_section].duration_ms;
#if !APP_ZONE2_MISSION_ENABLE
    s_section_progress_started=0U;
#endif
    s_generation=0U;
    s_correction=(FusionMotionVector){0};s_zone2_heading_controller=(HeadingHoldController){0};
    g_zone2_phase=ZONE2_TRACK;
}

#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_MISSION_ENABLE
static uint32_t qr_stop_waits_for_code(void)
{
    const Zone2NavRoute *route=&s_schedule.route;
    const Zone2MotionSection *section=&s_trajectory.sections[s_section];
    const Zone2MotionSpan *last;
    FusionPoint scan;
    if(s_schedule.qr_returning) return section->terminal && !scan_has_code();
    if(!route->qr_stop || !route->qr_edge || route->qr_edge>=route->reference.count ||
       !section->span_count) return 0U;
    last=&s_trajectory.spans[section->first_span+section->span_count-1U];
    scan=route->reference.points[route->qr_edge];
    return (last->kind==SPAN_LINE || last->kind==SPAN_S_LINE) &&
        last->data.line.to.x_mm==scan.x_mm && last->data.line.to.y_mm==scan.y_mm &&
        !scan_has_code();
}
#endif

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

static float radar_arrival_heading_deg(void)
{
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_RADAR_NAV_ENABLE
    /* The opening route can combine the scanner and first source leg. */
    const uint32_t finished=s_schedule.leg+s_schedule.route.completed_legs;
    if(!s_schedule.qr_returning) {
        if(finished==2U || finished==5U) return SOURCE_YAW_READY_DEG;
        if(finished==4U) return 1.5f;
        if(finished==3U || finished==6U) return ZONE2_ROUGH_STATION_HEADING_DEG;
    }
#endif
    return ZONE2_RADAR_STATION_HEADING_DEG;
}

static uint32_t radar_station(void)
{
    return s_schedule.route.visited_mask && s_trajectory.sections[s_section].terminal &&
        !return_terminal_section();
}

#if ZONE2_STATION_HANDOFF
static uint32_t station_uses_visual_handoff(void)
{
    const uint32_t finished=s_schedule.leg+s_schedule.route.completed_legs;
    return radar_station() && !s_schedule.qr_returning && finished>=2U && finished<=7U;
}

static uint32_t station_step_clear(FusionPoint from,FusionPoint target,
    float from_yaw,float target_yaw,float travel_reserve_mm);

static uint32_t station_terminal_clear(const FusionObservation *pose,
    const FusionMotionVector *endpoint)
{
    /* Reuse the single visual-step cap as a conservative handoff distance.
     * Check the complete yaw sweep at the actual center without chasing map XY. */
    return hypotf(pose->position.x_mm-endpoint->x,pose->position.y_mm-endpoint->y)<=STATION_STEP_MM &&
        current_map() && station_step_clear(pose->position,pose->position,
            s_live_map_heading_deg,endpoint->yaw/ZONE2_DEG_TO_RAD,STATION_SWEEP_RESERVE_MM);
}
#endif

static uint32_t stationary_radar_turn(uint32_t section)
{
    return section<s_trajectory.section_count &&
        s_trajectory.sections[section].rolling_turn_exit==ZONE2_RADAR_STATIONARY_TURN;
}

static uint32_t source_to_coarse_fast_turn(void)
{
    return APP_ZONE2_LOCAL_ASTAR && (s_schedule.leg==2U || s_schedule.leg==5U);
}

static uint32_t line_before_stationary_radar_turn(void)
{
    const Zone2MotionSection *line=&s_trajectory.sections[s_section];
    uint32_t kind;
    if(!s_schedule.route.visited_mask || s_endpoint_recovery || line->terminal ||
       !line->span_count || !stationary_radar_turn(s_section+1U) ||
       (s_trajectory.sections[s_section+1U].terminal && !source_to_coarse_fast_turn())) return 0U;
    kind=s_trajectory.spans[line->first_span+line->span_count-1U].kind;
    return kind==SPAN_LINE || kind==SPAN_S_LINE;
}

static uint32_t line_zero_wheels_observed(const ChassisZone2CanStatus *can,uint32_t now)
{
    uint32_t i;
    if(can->position_mask!=0x0FU) return 0U;
    /* Command 4 completes in phase 6. Genuine wheel reads use phases 1/3/5
     * and complete within their own slots. */
    for(i=0U;i<4U;i++)
        if(can->wheel_decirpm[i] || !newer(can->wheel_ms[i],s_line_zero_ack_ms) ||
           now-can->wheel_ms[i]>ZONE2_LINE_ZERO_WHEEL_AGE_MS) return 0U;
    return 1U;
}

static uint32_t return_pose_inside(const FusionObservation *pose)
{
    const float budget=s_config.position_budget_mm;
    return Zone2NavPath_InsideReturn(s_schedule.start_id,pose->position,pose->heading_deg,
        budget,s_config.heading_budget_deg,1U) &&
        Zone2NavPath_InsideReturn(s_schedule.start_id,pose->position,s_live_map_heading_deg,
        budget,s_config.heading_budget_deg,1U);
}

float AppZone2_MapYawRateLimitDps(void)
{
    float target;
    uint32_t turn;
    if(s_schedule.phase!=ZONE2_SCHEDULE_ACTIVE ||
       (g_zone2_phase!=ZONE2_TRACK && g_zone2_phase!=ZONE2_SECTION_ZERO && g_zone2_phase!=ZONE2_STOP))
        return ODOM_YAW_DEFAULT_RATE_DPS;
    if(s_endpoint_recovery || s_rolling_turn_tail || stationary_radar_turn(s_section))return 280.0f;
    turn=Zone2MotionReference_TurnTarget(&s_trajectory,s_section,(int32_t)(now_ms()-s_section_ms),&target);
    /* Keep the turn bound through the measured angular coast onto the line. */
    if(turn==1U || (turn==2U && turn_tail_pending(target/ZONE2_DEG_TO_RAD)))return 280.0f;
    return ODOM_YAW_DEFAULT_RATE_DPS;
}

static float section_position_tolerance(void)
{return ZONE2_SECTION_POSITION_MM;}
static uint32_t section_error(const FusionObservation *pose,const FusionMotionVector *endpoint,float *error)
{
    const float position=hypotf(pose->position.x_mm-endpoint->x,pose->position.y_mm-endpoint->y);
    const uint32_t station=radar_station();
    const float heading=(station?s_live_map_heading_deg:pose->heading_deg)-endpoint->yaw/ZONE2_DEG_TO_RAD;
    float yaw;
    if (!(position<=FLT_MAX && heading>=-FLT_MAX && heading<=FLT_MAX)) return 0U;
    yaw=fabsf(remainderf(heading,360.0f))/(station?radar_arrival_heading_deg():ZONE2_SECTION_HEADING_DEG);
#if ZONE2_STATION_HANDOFF
    if(station_uses_visual_handoff()) {
        *error=yaw;
        return 1U;
    }
#endif
    *error=fmaxf(position/section_position_tolerance(),yaw);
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
    uint32_t i,turn,return_capture,roll,xy_only,waiting_first_turn=0U,handoff_finish=0U;
#if ZONE2_STATION_HANDOFF
    uint32_t visual_handoff;
#endif
    uint32_t stationary=stationary_radar_turn(s_section);
    const uint32_t fresh_turn=newer(s_live_heading_angle_ms,s_section_ms) &&
        newer(s_live_heading_rate_ms,s_section_ms);

    /* A post-STOP retry corrects the completed endpoint only. Never replay
     * the last line/90deg reference ramp when its session is reopened. */
    if(s_endpoint_recovery)sample=next=end;
    if (s_generation) {
        if (can->ack_generation!=s_generation || can->ack_mask!=0x0FU ||
            can->tx_complete_mask!=0x0FU) {
            fail(ZONE2_FAULT_BACKEND);
            return;
        }
        s_correction=s_proposed;
        s_generation=0U;
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_LOCAL_ASTAR && !APP_MOTOR_OFFLINE_ONLY
        if(s_station_trim_phase==STATION_TRIM_ZERO && s_line_zero_pending) {
            s_line_zero_ack_ms=can->reply_ms[3];
            s_line_zero_pending=0U;
        }
#endif
    }
    roll=(!stationary || fresh_turn) &&
        Zone2MotionReference_CanRollFromTurn(&s_trajectory,s_section,pose->position,
            s_live_map_heading_deg,s_odom_map_heading_deg,s_live_map_yaw_rate_dps);
    if(!s_endpoint_recovery && roll) {
        s_section++;
        start_section(can->next_batch_ms);
        s_rolling_turn_tail=roll && !stationary;
        stationary=stationary_radar_turn(s_section);
        sample=(int32_t)(pose->sample_ms-s_section_ms);
        next=0;
        end=(int32_t)s_trajectory.sections[s_section].duration_ms;
    }
    xy_only=sample>=end && (int32_t)(pose->now_ms-s_section_ms)>=end &&
        line_before_stationary_radar_turn();
    if(xy_only && s_trajectory.sections[s_section+1U].terminal && source_to_coarse_fast_turn()) {
        if(hypotf(pose->vx_mm_s,pose->vy_mm_s)<=30.0f &&
           fabsf(s_live_map_yaw_rate_dps)<=s_config.stop_omega_deg_s) {
            s_section++;
            start_section(can->next_batch_ms);
            stationary=1U;
            sample=(int32_t)(pose->sample_ms-s_section_ms);
            next=0;
            end=(int32_t)s_trajectory.sections[s_section].duration_ms;
            xy_only=0U;
        } else {
            if(!submit_zero(can)) { fail(ZONE2_FAULT_BACKEND);return; }
            s_generation=can->ack_generation+1U;
            s_proposed=(FusionMotionVector){0};
            return;
        }
    }
    if (!Zone2MotionReference_Sample(&s_trajectory,s_section,sample,&in.reference)) {
        reference_fault(__LINE__);
        return;
    }
    in.measured=(FusionMotionVector){pose->position.x_mm,pose->position.y_mm,pose->heading_deg*ZONE2_DEG_TO_RAD};
    in.committed=s_correction;
    if(xy_only) {
        if(hypotf(in.reference.x-in.measured.x,in.reference.y-in.measured.y)<=
           s_config.position_budget_mm) {
            if(!submit_zero(can)) {
                fail(ZONE2_FAULT_BACKEND);
                return;
            }
            s_generation=can->ack_generation+1U;
            s_proposed=(FusionMotionVector){0};
            s_line_zero_pending=1U;
            g_zone2_reference_status=FUSION_FOLLOW;
            g_zone2_phase=ZONE2_SECTION_ZERO;
            return;
        }
        /* Keep bounded position feedback while dropping the old yaw target. */
        in.direct_yaw_enabled=1U;
        in.direct_measured_yaw_rad=s_live_map_heading_deg*ZONE2_DEG_TO_RAD;
        next=end;
    }
    turn=xy_only?0U:Zone2MotionReference_TurnTargets(&s_trajectory,s_section,next,&turn_target,&previous_turn);
    if(turn && turn_target!=previous_turn && !s_second_turn_released) {
        /* Both moving blends and their tails have full turning clearance.
         * Carry a small residual into the second target on schedule. */
        if(!turn_heading_in_band(previous_turn/ZONE2_DEG_TO_RAD,ZONE2_NEXT_TURN_CARRY_DEG)) {
            waiting_first_turn=1U;
            turn_target=previous_turn;
            turn=1U;
        } else s_second_turn_released=1U;
    }
    if(s_endpoint_recovery) {turn=1U;turn_target=in.reference.yaw;}
    if(!xy_only && s_rolling_turn_tail) {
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
    if(radar_station() && sample>=end) {
        turn=1U;
        turn_target=in.reference.yaw;
    }
    if(turn) {
        in.reference.yaw=turn_target;
        /* Return to the existing line PD once inside its validated heading envelope. */
        if(stationary || turn==1U || turn_tail_pending(turn_target/ZONE2_DEG_TO_RAD)) {
            in.direct_yaw_enabled=1U;
            in.direct_yaw_rad_s=FusionMotion_TurnYawRate(turn_target,s_live_map_heading_deg);
            in.direct_measured_yaw_rad=s_live_map_heading_deg*ZONE2_DEG_TO_RAD;
            s_zone2_heading_controller=(HeadingHoldController){0};
        }
    }
    in.reference_complete=!waiting_first_turn && (int32_t)(pose->now_ms-s_section_ms)>=end;
    /* Try the rolling exit first. An already quiet turn can also finish
     * through the ordinary zero-ack handoff if the rolling gate stayed closed. */
    if(!stationary && s_trajectory.sections[s_section].rolling_turn_exit &&
       (!measured_quiet(pose) || !turn_heading_in_band(in.reference.yaw/ZONE2_DEG_TO_RAD,
            ZONE2_SECTION_HEADING_DEG))) in.reference_complete=0U;
    in.capture_complete=sample>=end;
    if(s_endpoint_recovery)in.reference_complete=in.capture_complete=1U;
#if ZONE2_STATION_HANDOFF
    visual_handoff=station_uses_visual_handoff();
#endif
#if APP_ZONE2_MISSION_ENABLE
    if(!stationary && !in.capture_complete && sample>=end/2 &&
#if ZONE2_STATION_HANDOFF
       !visual_handoff &&
#endif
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
    if(stationary && !s_endpoint_recovery) {
        /* Allow terminal XY trim only after the turn has reached its heading. */
        in.stationary_turn=!s_trajectory.sections[s_section].terminal ||
            !fresh_turn || fabsf(s_live_map_yaw_rate_dps)>s_config.stop_omega_deg_s ||
            fabsf(remainderf(in.reference.yaw/ZONE2_DEG_TO_RAD-s_live_map_heading_deg,360.0f))>
                radar_arrival_heading_deg();
        if(in.stationary_turn) in.reference_complete=0U;
    }
    if(radar_station() &&
       fabsf(remainderf(in.reference.yaw/ZONE2_DEG_TO_RAD-s_live_map_heading_deg,360.0f))>
            radar_arrival_heading_deg()) in.reference_complete=0U;
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_LOCAL_ASTAR && !APP_MOTOR_OFFLINE_ONLY
    if(radar_station() && in.capture_complete) {
        const float yaw_error=fabsf(remainderf(in.reference.yaw/ZONE2_DEG_TO_RAD-
            s_live_map_heading_deg,360.0f));
        const uint32_t heading_ready=yaw_error<=radar_arrival_heading_deg() &&
            fabsf(s_live_map_yaw_rate_dps)<=s_config.stop_omega_deg_s;

#if ZONE2_STATION_HANDOFF
        const uint32_t clear=!visual_handoff || station_terminal_clear(pose,&in.reference);
#else
        const uint32_t clear=1U;
#endif
        if(s_station_trim_phase==STATION_TRIM_ENTRY ||
           (s_station_trim_phase==STATION_TRIM_YAW && (heading_ready || !fresh_turn || !clear)) ||
           (s_station_trim_phase==STATION_TRIM_SETTLED && (!heading_ready || !fresh_turn || !clear))) {
            s_station_trim_phase=STATION_TRIM_ZERO;
            s_line_zero_pending=1U;
        } else if(s_station_trim_phase==STATION_TRIM_ZERO && !s_line_zero_pending &&
                  fresh_turn && (int32_t)(pose->now_ms-s_section_ms)>=end &&
                  line_zero_wheels_observed(can,pose->now_ms) &&
                  newer(pose->sample_ms,s_line_zero_ack_ms) &&
                  newer(s_live_heading_angle_ms,s_line_zero_ack_ms) &&
                  newer(s_live_heading_rate_ms,s_line_zero_ack_ms) && measured_quiet(pose)) {
            if(!clear) {
                reference_fault(__LINE__);
                return;
            }
#if ZONE2_STATION_HANDOFF
            /* Translation has settled and the station yaw sweep is allowed.
             * Restore the tray without waiting for the remaining yaw trim. */
            if(visual_handoff && !APP_ZONE2_CHASSIS_ONLY && !CarrierPwm_SetTravel(0U)){
                fail(ZONE2_FAULT_STATION);
                return;
            }
#endif
            s_station_trim_phase=heading_ready?STATION_TRIM_SETTLED:STATION_TRIM_YAW;
        }
        in.stationary_turn=s_station_trim_phase!=STATION_TRIM_SETTLED;
        in.station_xy_trim=!in.stationary_turn;
#if ZONE2_STATION_HANDOFF
        if(visual_handoff) {
            /* Once the normal reference ends, only HWT may command a correction. */
            in.stationary_turn=1U;
            in.station_xy_trim=0U;
            handoff_finish=s_station_trim_phase==STATION_TRIM_SETTLED;
            if(yaw_error<=radar_arrival_heading_deg()) in.direct_yaw_rad_s=0.0f;
        }
#endif
        if(in.stationary_turn) in.reference_complete=0U;
        if(s_station_trim_phase!=STATION_TRIM_YAW) in.direct_yaw_rad_s=0.0f;
    }
#endif
    if(xy_only) in.reference_complete=0U;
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
        const int32_t axis=Zone2MotionReference_StraightDirection(&s_trajectory,s_section,
            next,next+(int32_t)FUSION_MOTION_FEEDBACK_PERIOD_MS+60);
        const float observed_deg=axis?s_live_map_heading_deg:pose->heading_deg;
        float kp,kd,correction,error;
        if(axis) {
            /* Convert the desired map velocity once using the current HWT heading. */
            in.measured.yaw=observed_deg*ZONE2_DEG_TO_RAD;
            in.straight_heading_pd=1U;
        }
        if(s_schedule.route.visited_mask && axis==2) {
            const float c=cosf(angle),s=sinf(angle);
            /* Increase left-strafe forward feedforward only at higher speeds. */
            for(i=0U;i<CHASSIS_WHEEL_COUNT;i++) {
                const float x=in.slot_to[i].x-in.slot_from[i].x;
                const float y=in.slot_to[i].y-in.slot_from[i].y;
                const float distance=fabsf(-x*s+y*c);
                const float speed=distance/.08f;
                const float blend=fminf(1.0f,fmaxf(0.0f,(speed-1000.0f)/400.0f));
                const float correction=(.00125f+.00075f*blend)*distance;
                in.slot_to[i].x+=correction*c;
                in.slot_to[i].y+=correction*s;
            }
        }
        if(fabsf(remainderf(target_deg-observed_deg,360.0f))<=10.0f) {
            if(axis==1 || axis==-1) {
                kp=axis>0?APP_SPEED_TRIAL160_FORWARD_HEADING_KP_RPM_PER_DEG:APP_SPEED_TRIAL160_HEADING_KP_RPM_PER_DEG;
                kd=axis>0?APP_SPEED_TRIAL160_FORWARD_HEADING_KD_RPM_PER_DPS:APP_SPEED_TRIAL160_HEADING_KD_RPM_PER_DPS;
            } else if(axis) {
                kp=axis>0?APP_SPEED_TRIAL160_LEFT_HEADING_KP_RPM_PER_DEG:APP_SPEED_TRIAL160_RIGHT_HEADING_KP_RPM_PER_DEG;
                kd=axis>0?APP_SPEED_TRIAL160_LEFT_HEADING_KD_RPM_PER_DPS:APP_SPEED_TRIAL160_RIGHT_HEADING_KD_RPM_PER_DPS;
            } else if(fabsf(body_forward)>1.0f && fabsf(body_lateral)>1.0f) {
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
                target_deg,observed_deg,
                pose->omega_deg_s,pose->now_ms,kp,kd,(float)APP_SPEED_TRIAL160_HEADING_MAX_RPM,
                &correction,&error)==1U) {
                in.heading_correction_rpm=correction;
                in.heading_pd_enabled=1U;
            }
        }
    }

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
    if(VEHICLE_RADAR_SCAN_ENABLE && !s_radar_stow_requested) {
        for(i=0U;i<CHASSIS_WHEEL_COUNT;i++)if(out.commands[i].speed_raw) {
            if(!RadarObserver_RequestCompetitionStow()){fail(ZONE2_FAULT_PATH);return;}
            s_radar_stow_requested=1U;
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
    if (out.finish_requested || handoff_finish) g_zone2_phase=ZONE2_SECTION_ZERO;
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
    if (APP_ZONE2_CHASSIS_ONLY) {
        g_zone2_phase=ZONE2_DONE;
    } else {
        s_mission.page1_pending=1U;
        g_zone2_phase=ZONE2_MISSION_DONE;
    }
    taskEXIT_CRITICAL();
#else
    g_zone2_phase=ZONE2_DONE;
#endif
    g_zone2_reference_status=FUSION_DONE;
}

#if APP_ZONE2_MISSION_ENABLE
static void release_to_prepare(const ChassisZone2CanStatus *can)
{
    if (!ChassisAuto_Zone2ReleaseCompleted(ZONE2_RUN_ID,can->session))
        fail(ZONE2_FAULT_BACKEND);
    else
        g_zone2_phase=ZONE2_PREPARE;
}

#if APP_ZONE2_RADAR_NAV_ENABLE
static void observe_qr_edge(const FusionObservation *pose)
{
    const FusionInput *in=&s_schedule.route.reference;
    const uint32_t edge=s_schedule.qr_returning?in->count-1U:s_schedule.route.qr_edge;
    FusionPoint before;
    float qr_y,scan_tolerance,in_x,in_y,dx,dyaw;
    if(!edge || edge>=in->count || s_schedule.phase!=ZONE2_SCHEDULE_ACTIVE ||
       (g_zone2_phase!=ZONE2_TRACK && g_zone2_phase!=ZONE2_SECTION_ZERO))return;
    before=in->points[edge-1U];
    qr_y=in->points[edge].y_mm;
    in_x=FIELD_SCAN_X_MM-before.x_mm;
    in_y=qr_y-before.y_mm;
    scan_tolerance=(s_schedule.route.qr_stop || before.y_mm==qr_y || qr_y==FIELD_SCAN_Y_MM)
        ?ZONE2_SECTION_POSITION_MM:0.0f;
    dx=pose->position.x_mm-FIELD_SCAN_X_MM;
    if(!s_qr_window_open && fabsf(dx)<0.5f*FIELD_GRID_SIZE_MM &&
       pose->position.y_mm>=qr_y-100.0f && pose->position.y_mm<FIELD_GRID_SIZE_MM) {
        /* Keep the window open through the leg for scanner decode latency. */
        taskENTER_CRITICAL();
        s_qr_window_ms=pose->sample_ms;
        s_qr_window_open=1U;
        taskEXIT_CRITICAL();
    }
    dyaw=remainderf(pose->heading_deg-90.0f,360.0f);
    if(fabsf(dx)<0.5f*FIELD_GRID_SIZE_MM && pose->position.y_mm>=qr_y-scan_tolerance &&
       pose->position.y_mm<FIELD_GRID_SIZE_MM && fabsf(dyaw)<=2.0f) {
        if(!g_zone2_mission_trace.scan_start_ms)
            g_zone2_mission_trace.scan_start_ms=pose->sample_ms;
        if(!g_zone2_qr_cross_ms[s_qr_retried] &&
           (pose->position.x_mm-FIELD_SCAN_X_MM)*in_x+(pose->position.y_mm-qr_y)*in_y>=
               -ZONE2_SECTION_POSITION_MM*hypotf(in_x,in_y)) {
            g_zone2_qr_cross_y_mm[s_qr_retried]=pose->position.y_mm;
            g_zone2_qr_cross_speed_mm_s[s_qr_retried]=hypotf(pose->vx_mm_s,pose->vy_mm_s);
            g_zone2_qr_cross_ms[s_qr_retried]=pose->sample_ms;
        }
    }
}

#else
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
    g_zone2_mission_trace.scan_end_ms=now;
    g_zone2_phase=ZONE2_PREPARE;
}
#endif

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
static uint32_t station_storage_kind(void)
{
    return g_zone2_phase==ZONE2_STATION_WAIT && !s_station_incoming && !s_mission.station_result &&
           (s_mission.station.kind==APP_ZONE2_STORAGE_BASE ||
            s_mission.station.kind==APP_ZONE2_STORAGE_STACK);
}

/* A separating projection is a lower bound on Euclidean clearance. Use the
 * entire centre segment and the exact support over the whole yaw interval,
 * including heading uncertainty. This refinement is for fixed yellow boxes
 * only. A failed proof never authorizes motion. */
static uint32_t storage_corner_clear(FusionPoint from,FusionPoint to,
    float lo,float hi,const FusionBox *box,float reserve)
{
    const float l=VEHICLE_BODY_LENGTH_MM*0.5f,w=VEHICLE_BODY_WIDTH_MM*0.5f;
    const float mid=(lo+hi)*0.5f;
    const float c=cosf(mid),s=sinf(mid);
    const float px=0.5f*(from.x_mm+to.x_mm),py=0.5f*(from.y_mm+to.y_mm);
    const float bx=fminf(box->max_x,fmaxf(box->min_x,px));
    const float by=fminf(box->max_y,fmaxf(box->min_y,py));
    const float dx=bx-px,dy=by-py;
    const float x=fminf(l,fmaxf(-l,c*dx+s*dy));
    const float y=fminf(w,fmaxf(-w,c*dy-s*dx));
    const float nx[]={dx,dx-c*x+s*y,c,-s,to.y_mm-from.y_mm};
    const float ny[]={dy,dy-s*x-c*y,s,c,from.x_mm-to.x_mm};
    uint32_t i;
    for(i=0;i<5U;i++){
        const float len=hypotf(nx[i],ny[i]);
        if(!(len>0.0f))continue;
        const float sign=nx[i]*dx+ny[i]*dy<0.0f?-1.0f:1.0f;
        const float ax=sign*nx[i]/len,ay=sign*ny[i]/len;
        const float edge=ax*(ax>=0.0f?box->min_x:box->max_x)+
                         ay*(ay>=0.0f?box->min_y:box->max_y);
        const float center=fmaxf(ax*from.x_mm+ay*from.y_mm,ax*to.x_mm+ay*to.y_mm);
        const float start=remainderf(lo-atan2f(ay,ax),360.0f*ZONE2_DEG_TO_RAD);
        const float extent=station_translation_support(start,start+(hi-lo),l,w);
        if(edge-center>extent+reserve+0.01f)return 1U;
    }
    return 0U;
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
    const float margin=fmaxf(travel_reserve_mm,STATION_SWEEP_RESERVE_MM)+s_config.position_budget_mm+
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
static uint32_t station_step_clear(FusionPoint from,FusionPoint target,
    float from_yaw,float target_yaw,float travel_reserve_mm)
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
    if (!(hull.min_x>0.0f && hull.min_y>0.0f &&
          hull.max_x<FIELD_SIZE_MM && hull.max_y<FIELD_SIZE_MM)) return 0U;
    for (i=0U;i<sizeof(yellow)/sizeof(yellow[0]);i++) {
        if (hull.min_x<=yellow[i].max_x && hull.max_x>=yellow[i].min_x &&
            hull.min_y<=yellow[i].max_y && hull.max_y>=yellow[i].min_y &&
            !station_sweep_box_clear(from,target,from_yaw,target_yaw,&yellow[i],travel_reserve_mm)) {
            if (!station_storage_kind() ||
                !storage_corner_clear(from,target,lo,hi,&yellow[i],
                    fmaxf(travel_reserve_mm,STATION_SWEEP_RESERVE_MM)+s_config.position_budget_mm))
                return 0U;
            g_storage_clearance_passes++;
        }
    }
#if APP_ZONE2_RADAR_NAV_ENABLE
    /* At a station the completed leg is no longer active, but its checked boxes
     * remain bound to this run and map. Refuse travel without that box set. */
    if (s_schedule.plan.input.identity.run_id!=s_schedule.run_id ||
        s_schedule.plan.input.identity.map_version!=s_schedule.map.context.map_generation ||
        s_schedule.plan.input.box_count<2U || s_schedule.plan.input.box_count>FUSION_BOXES)
        return 0U;
    for (i=0U;i<s_schedule.plan.input.box_count;i++) {
        const FusionBox *box=&s_schedule.plan.input.boxes[i];
        if (hull.min_x<=box->max_x && hull.max_x>=box->min_x &&
            hull.min_y<=box->max_y && hull.max_y>=box->min_y &&
            !station_sweep_box_clear(from,target,from_yaw,target_yaw,box,travel_reserve_mm)) return 0U;
    }
#endif
    return 1U;
}

uint32_t AppZone2_SourceSideClear(uint32_t ticket,uint32_t reverse)
{
    AppMapPose map;
    FusionPoint current,target;
    float radians;
    AppOdometry_ReadMap(&map);
    if (!ticket || ticket!=s_mission.station.ticket || ticket!=s_station_fixed.ticket ||
        g_zone2_phase!=ZONE2_STATION_WAIT || s_station_incoming || s_mission.station_result ||
        map.pose.continuity_lost || map.pose.local_origin)
        return APP_SOURCE_SIDE_REJECT;
    if (!map.based || !map.pose.valid || map.pose.reasons ||
        now_ms()-map.pose.sample_ms>ZONE2_POSE_MS)
        return APP_SOURCE_SIDE_TRANSIENT;
    current=(FusionPoint){map.pose.x_mm,map.pose.y_mm};
    radians=map.pose.heading_deg*ZONE2_DEG_TO_RAD;
    target.x_mm=current.x_mm+(reverse?-APP_ZONE2_SOURCE_SIDE_MM:APP_ZONE2_SOURCE_SIDE_MM)*sinf(radians);
    target.y_mm=current.y_mm-(reverse?-APP_ZONE2_SOURCE_SIDE_MM:APP_ZONE2_SOURCE_SIDE_MM)*cosf(radians);
    if (!station_step_clear(current,target,map.pose.heading_deg,map.pose.heading_deg,STATION_SWEEP_RESERVE_MM))
        return APP_SOURCE_SIDE_REJECT;
    if (!AppZone2_SourceHeadingReady() || SourceBodyStep_Busy() ||
        s_station_fixed.translation_epoch!=s_station_translation_epoch)
        return APP_SOURCE_SIDE_TRANSIENT;
    return APP_SOURCE_SIDE_CLEAR;
}

/* Per-visit observations, not rejected commands. Preserve PixelTrace layout. */
volatile uint32_t g_visual_clearance_conflicts[6];
static uint32_t station_clearance_blocks(FusionPoint from,FusionPoint to,
    float heading,float target_heading,float reserve,uint32_t visual)
{
    if(station_step_clear(from,to,heading,target_heading,reserve))return 0U;
    if(!visual)return 1U;
    g_visual_clearance_conflicts[pixel_trace-g_pixel_trace]++;
    return 0U;
}

static uint32_t station_step_target(const FusionObservation *pose,uint32_t request,
    uint32_t direction,float amount,float turn_step_deg,uint32_t visual)
{
    static const float offset[]={0.0f,90.0f,-90.0f,180.0f};
    float angle;
    s_station_body.target=pose->position;
    s_station_body.target_yaw=pose->heading_deg;
    if (request==2U) {
        if (direction>3U || !(amount>=STATION_MIN_TRANSLATION_MM && amount<=STATION_STEP_MM)) return 0U;
        angle=(pose->heading_deg+offset[direction])*ZONE2_DEG_TO_RAD;
        s_station_body.target.x_mm+=amount*cosf(angle);
        s_station_body.target.y_mm+=amount*sinf(angle);
    } else if (request==3U) {
        if (!(fabsf(amount)>STATION_STOP_DEG && fabsf(amount)<=turn_step_deg+0.5f)) return 0U;
        s_station_body.target_yaw+=amount;
    } else return 0U;
    /* Alignment is a chain of explicit bounded requests, each from its fresh measured pose. */
    if (!(hypotf(s_station_body.target.x_mm-pose->position.x_mm,
                 s_station_body.target.y_mm-pose->position.y_mm)<=STATION_STEP_MM+0.01f) ||
        !(fabsf(remainderf(s_station_body.target_yaw-pose->heading_deg,360.0f))<=turn_step_deg+0.5f))
        return 0U;
    return !station_clearance_blocks(pose->position,s_station_body.target,
            pose->heading_deg,s_station_body.target_yaw,STATION_SWEEP_RESERVE_MM,visual);
}

/* A frame defines a fixed map goal. Move the checked horizon, not the goal,
 * as odometry advances. Never reapply the same camera delta to a newer pose. */
static struct {FusionPoint goal;float yaw,start_yaw;uint32_t active;} s_follow;
static struct {FusionPoint p;float yaw;uint32_t ms;} s_images[32];
static uint32_t s_image_count;
static void station_history(const FusionObservation *pose,uint32_t now)
{
    uint32_t i=s_image_count%32U;
    if(s_image_count && now-s_images[(s_image_count-1U)%32U].ms<17U)return;
    s_images[i].p=pose->position;s_images[i].yaw=pose->heading_deg;s_images[i].ms=now;
    s_image_count++;
}
static uint32_t station_horizon(const FusionObservation *pose)
{
    const float dx=s_follow.goal.x_mm-pose->position.x_mm,dy=s_follow.goal.y_mm-pose->position.y_mm;
    const float d=hypotf(dx,dy),angle=remainderf(s_follow.yaw-pose->heading_deg,360.0f);
    const uint32_t storage=station_storage_kind();
    uint32_t tier=storage?(d>STATION_STEP_MM?0U:(d>10.0f?1U:2U)):0U;
    if(!isfinite(d) || !isfinite(angle))return 0U;
    {
        const StationXYGrade g=s_station_xy_grades[tier];
        const float f=d>g.distance_mm?g.distance_mm/d:1.0f;
        s_station_xy_grade=tier;
        s_station_body.target=(FusionPoint){pose->position.x_mm+f*dx,pose->position.y_mm+f*dy};
        s_station_body.target_yaw=pose->heading_deg+fmaxf(-g.step_deg,fminf(g.step_deg,angle));
    }
    /* The visual command records clearance once, after choosing the normal tier. */
    if(storage)g_storage_blocked_axis=0U;
    return 1U;
}
#include "v9_drive.inc"
static uint32_t station_vision_target(const FusionObservation *pose,const StationVision *v)
{
    FusionPoint origin=pose->position;
    float h=pose->heading_deg,c,s,right=v->right_mm;
    uint32_t i,best=40U;
    if(s_mission.station.kind!=APP_ZONE2_SOURCE && v->request==STATION_VISION_XY){
        if(v9_selected.seq!=v->frame||v9_selected.pose!=v->pose)return 0;
        v9_active=v9_selected;s_follow.active=1;return 1;
    }
    if(v->request!=STATION_VISION_XY)
        return station_step_target(pose,v->request,v->direction,v->amount,STATION_STEP_DEG,1U);
    if(s_station_body.phase!=STATION_BODY_IDLE){
        for(i=0U;i<s_image_count && i<32U;i++){
            const uint32_t dt=v->observed_ms-s_images[i].ms;
            const uint32_t age=dt<0x80000000U?dt:0U-dt;
            if(age<best){best=age;origin=s_images[i].p;h=s_images[i].yaw;}
        }
        /* A frame captured before the current motion belongs to its stationary origin. */
        if(best==40U){
            if((int32_t)(v->observed_ms-s_station_body.started_ms)>0)return 0U;
            origin=s_station_body.anchor;h=s_follow.start_yaw;
        }
    }
    c=cosf(h*ZONE2_DEG_TO_RAD);s=sinf(h*ZONE2_DEG_TO_RAD);
    if(s_mission.station.kind==APP_ZONE2_STORAGE_BASE && right<0.0f)right=fminf(0.0f,right+8.0f);
    s_follow.goal=(FusionPoint){origin.x_mm+v->amount*c+right*s,origin.y_mm+v->amount*s-right*c};
    if(s_mission.station.kind==APP_ZONE2_SOURCE){
        const float source_dx=FIELD_GRID_SIZE_MM*4.5f-FIELD_RAW_X_MM;
        const float source_dy=FIELD_GRID_SIZE_MM*2.5f-FIELD_RAW_Y_MM;
        const float source_length=hypotf(source_dx,source_dy);
        if(source_length>0.0f){
            s_follow.goal.x_mm+=SOURCE_VISION_APPROACH_ADVANCE_MM*source_dx/source_length;
            s_follow.goal.y_mm+=SOURCE_VISION_APPROACH_ADVANCE_MM*source_dy/source_length;
        }
        if(v9_selected.legacy)s_follow.goal.x_mm+=SOURCE_X_BIAS_MM;
    }
    s_follow.yaw=s_mission.station.kind==APP_ZONE2_STORAGE_STACK?h+v->turn_deg:s_station_body.nominal_yaw;
    s_follow.active=station_horizon(pose);
    if(!s_follow.active)return 0U;
    if(s_mission.station.kind==APP_ZONE2_STORAGE_STACK){
        s_stack_alignment.target=s_follow.goal;s_stack_alignment.run=s_mission.station.ticket;
        s_stack_alignment.pose=v->pose;s_stack_alignment.frame=v->frame;
        s_stack_alignment.observed_ms=v->observed_ms;
        s_stack_alignment.stopped_ms=s_stack_alignment.arrived=0U;
    }
    return 1U;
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
    const float dx=s_station_body.target.x_mm-pose->position.x_mm;
    const float dy=s_station_body.target.y_mm-pose->position.y_mm;
    const float distance=hypotf(dx,dy);
    const uint32_t yaw_only=visual && s_station_body.source_yaw_correction;
    const uint32_t coupled=visual && !yaw_only;
    const float target_yaw=s_station_body.target_yaw;
    const float angle=remainderf(target_yaw-s_live_map_heading_deg,360.0f);
    const float heading=pose->heading_deg*ZONE2_DEG_TO_RAD;
    const float c=cosf(heading),s=sinf(heading);
    const float mm_s_per_rpm=g_chassis_geometry.wheel_diameter_mm*(180.0f*ZONE2_DEG_TO_RAD/60.0f);
    const StationXYGrade grade=s_station_xy_grades[s_station_xy_grade];
    const float reserve=coupled?station_xy_reserve():STATION_SWEEP_RESERVE_MM;
    float brake=accel?sqrtf(2.0f*(float)accel*mm_s_per_rpm*distance):
        (float)limit*mm_s_per_rpm;
    /* Travel at one wire speed unit over one feedback batch. */
    const float quantum_rpm=1.0f/(float)ZDT_EMM_RPM_TO_RAW;
    const float quantum_mm=(float)FUSION_MOTION_FEEDBACK_PERIOD_MS*0.001f*mm_s_per_rpm*quantum_rpm;
    const uint32_t source=s_mission.station.kind==APP_ZONE2_SOURCE;
    const float position_stop_mm=fmaxf(coupled?(source?2.0f*STATION_STOP_MM:grade.stop_mm):
        STATION_STOP_MM,quantum_mm);
    if(coupled && !source)return V9_Commands(pose,commands,at_target,limit);
    if(coupled && !source && accel)
        brake=fmaxf(quantum_rpm*mm_s_per_rpm,
            sqrtf(2.0f*(float)accel*mm_s_per_rpm*fmaxf(0.0f,distance-position_stop_mm))-
            (float)accel*mm_s_per_rpm*(float)FUSION_MOTION_FEEDBACK_PERIOD_MS*0.001f);
    const float turn_radius_mm=0.5f*(g_chassis_geometry.track_width_mm+g_chassis_geometry.wheelbase_mm);
    const float yaw_stop_deg=fmaxf(coupled?grade.stop_deg:STATION_STOP_DEG,
        quantum_mm/(turn_radius_mm*ZONE2_DEG_TO_RAD));
    const float tier_cap=coupled && station_storage_kind()?
        (s_station_xy_grade==0U?30.0f:7.0f):(float)limit;
    const float gain=!yaw_only && distance>position_stop_mm?
        fminf(visual?(5.0f*STATION_CORRECTION_SPEED_SCALE):1.2f,
              fminf(tier_cap*mm_s_per_rpm,brake)/distance):0.0f;
    const uint32_t source_yaw=s_station_body.source_yaw_correction;
    const float yaw_cap_dps=SOURCE_YAW_MAX_DEG_S*STATION_CORRECTION_SPEED_SCALE;
    const float yaw_gain_dps_per_deg=2.0f*STATION_CORRECTION_SPEED_SCALE;
    const float yaw_command=fabsf(angle)>yaw_stop_deg?
        fmaxf(-yaw_cap_dps,fminf(yaw_cap_dps,yaw_gain_dps_per_deg*angle))*ZONE2_DEG_TO_RAD:0.0f;
    ChassisBodyVelocity body={gain*(dx*c+dy*s),gain*(dy*c-dx*s),
        yaw_command};
    ChassisWheelSpeeds wheels;
    if (!(distance<=(coupled?grade.distance_mm:STATION_STEP_MM)+reserve &&
        fabsf(angle)<=2.0f*(coupled?grade.step_deg:(source_yaw?SOURCE_YAW_STEP_DEG:STATION_STEP_DEG))) ||
        station_clearance_blocks(pose->position,s_station_body.target,
            s_live_map_heading_deg,target_yaw,reserve,coupled)) return 0U;
    *at_target=(yaw_only || distance<=position_stop_mm) && fabsf(angle)<=yaw_stop_deg;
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

uint32_t Pixel_TimeoutRelease(uint32_t ticket)
{
 AppMapPose map;
 uint32_t stamp;
 if(!pixel_expired || !pixel_safe || !ticket || ticket!=pixel_trace->ticket ||
    ticket!=s_mission.station.ticket || g_zone2_phase!=ZONE2_STATION_WAIT ||
    s_station_incoming || s_mission.station_result || pixel_trace->result ||
    g_chassis_auto_active || SourceBodyStep_Busy() || g_source_body_step_request ||
    !g_low_wheel_hold_ready || !RegionDispatch_ObservationReady(ticket,&stamp))return 0U;
 AppOdometry_ReadMap(&map);
 if(!map.based || !map.pose.valid || map.pose.local_origin || map.pose.continuity_lost ||
    map.pose.reasons || now_ms()-map.pose.sample_ms>ZONE2_POSE_MS)return 0U;
 /* Only record the actual stopped pose. No fake frame, anchor or heading. */
 s_station_fixed.ticket=ticket;s_station_fixed.translation_epoch=s_station_translation_epoch;
 s_station_fixed.aligned=(FusionPoint){map.pose.x_mm,map.pose.y_mm};
 pixel_trace->release_ms=now_ms();pixel_trace->result=2U;
 return 1U;
}
/* V11.1.9: source-station vision timeout release only. Recompute heading_ready
 * from the same station's fresh, healthy measured heading; never force 1. */
static void source_timeout_heading_ready(const AppHeadingSource *heading,
    uint32_t observed,uint32_t now)
{
    uint32_t source_timeout;
    float yaw_error;
    taskENTER_CRITICAL();
    source_timeout=g_zone2_phase==ZONE2_STATION_WAIT && !s_station_incoming &&
        s_mission.station.kind==APP_ZONE2_SOURCE && pixel_trace->result==2U &&
        pixel_trace->ticket==s_mission.station.ticket;
    taskEXIT_CRITICAL();
    if(!source_timeout)return;
    if(!observed || !heading || !heading->healthy ||
       fabsf(heading->rate_dps)>360.0f ||
       App_HeadingFrameAge(heading,now,1U)>=ODOM_YAW_MAX_AGE_MS ||
       App_HeadingFrameAge(heading,now,2U)>=ODOM_YAW_MAX_AGE_MS){
        s_station_body.heading_ready=0U;
        return;
    }
    if(!v9_observation.legacy){
        s_station_body.heading_ready=fabsf(RingHeadingError(s_live_map_heading_deg))<=1.0f;
    }else{
        yaw_error=remainderf(s_station_body.nominal_yaw-s_live_map_heading_deg,360.0f);
        s_station_body.heading_ready=fabsf(yaw_error)<=SOURCE_YAW_READY_DEG;
    }
}

static void station_body_service(const ChassisZone2CanStatus *can,const FusionObservation *pose,
    const AppHeadingSource *heading,uint32_t observed,uint32_t now)
{
    ChassisMotorCommand commands[4];
    uint32_t request=g_source_body_step_request,at_target;
    uint32_t i;
    float amount;
    StationVision vision={0};
    const uint32_t source=s_mission.station.kind==APP_ZONE2_SOURCE;
    const uint16_t limit=(uint16_t)(90.0f*STATION_CORRECTION_SPEED_SCALE+0.5f);
    const uint16_t accel=(uint16_t)(100.0f*STATION_CORRECTION_SPEED_SCALE+0.5f);
    const int32_t delta=(int32_t)(8.0f*STATION_CORRECTION_SPEED_SCALE+0.5f);
    const uint16_t xy_limit=limit,xy_accel=accel;
    const int32_t xy_delta=delta;

    source_timeout_heading_ready(heading,observed,now);
    if(observed)station_history(pose,now);
    if(!s_station_incoming && !pixel_trace->result){
        const float e=v9_observation.legacy?remainderf(s_station_body.nominal_yaw-s_live_map_heading_deg,360.0f):RingHeadingError(s_live_map_heading_deg);
        pixel_arrival(now);
        pixel_trace->refused=g_source_align_rejected-pixel_reject_start;
        pixel_trace->yaw_mdeg=(int32_t)lroundf(e*1000.0f);
        pixel_turn=fabsf(e)<=1.0f?0.0f:fmaxf(-8.0f,fminf(8.0f,2.0f*e));
        pixel_safe=0U;
        if(pixel_due(now)){
            if(!pixel_expired)pixel_trace->deadline_ms=now;
            pixel_expired=1U;v9_cancel=1U;s_station_vision.pending=0U;
            if(s_station_body.phase!=STATION_BODY_IDLE)s_station_body.closing=1U;
        }
    }
    if (request==9U) {
        fail(ZONE2_FAULT_STATION);
        return;
    }
    if (s_station_body.phase==STATION_BODY_IDLE) {
        if (s_mission.station_result) return;
        if(!request) {
            uint32_t stamp;
            if(pixel_trace->result || s_station_incoming)return;
            if(!RegionDispatch_ObservationReady(s_mission.station.ticket,&stamp))return;
        }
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
            /* First observation-ready, held and stationary tick. Never wait
             * for a camera frame or restart on a correction / pose change. */
            if(!pixel_clock_running){
                pixel_clock_ms=now;
                g_pixel_ready_ms[pixel_trace-g_pixel_trace]=now;
                pixel_clock_running=1U;
            }
            if(pixel_expired){pixel_safe=1U;return;}
            if(!v9_observation.legacy){
                const float yaw_error=RingHeadingError(s_live_map_heading_deg);
                s_station_body.heading_ready=fabsf(yaw_error)<=1.0f;

                vision=station_vision_take();
                if(vision.pending && !station_observation_fresh(vision.observed_ms,now))vision.pending=0U;
                if(vision.pending && vision.request==STATION_VISION_XY)v9_active=v9_selected;
                else {
                    if(pixel_turn==0.0f)return;
                    memset(&v9_active,0,sizeof(v9_active));
                    vision.pending=0U;
                }
                if(!V9_Commands(pose,commands,&at_target,limit)){
                    g_source_align_rejected++;return;
                }
                if(at_target)return;
            }else{
                const float yaw_error=remainderf(s_station_body.nominal_yaw-s_live_map_heading_deg,360.0f);
                s_station_body.heading_ready=fabsf(yaw_error)<=(source?SOURCE_YAW_READY_DEG:
                    Zone2_StationHeadingTolerance(s_mission.station.kind));

                vision=station_vision_take();
                if(vision.pending && !station_observation_fresh(vision.observed_ms,now))vision.pending=0U;
                s_station_body.source_yaw_correction=source && !s_station_body.heading_ready && !vision.pending;
                if(s_station_body.source_yaw_correction) {
                    const float turn=fmaxf(-SOURCE_YAW_STEP_DEG,
                        fminf(SOURCE_YAW_STEP_DEG,yaw_error));
                    FusionObservation turn_pose=*pose;
                    turn_pose.heading_deg=s_live_map_heading_deg;

                    float step=turn;
                    while(!station_step_target(&turn_pose,3U,0U,step,SOURCE_YAW_STEP_DEG,0U)){
                        if(!station_storage_kind()){g_source_align_rejected++;return;}
                        step*=0.5f;
                        if(!(fabsf(step)>STATION_STOP_DEG)){
                            g_storage_blocked_axis=1U;g_source_align_rejected++;return;
                        }
                    }
                    if(!station_step_commands(pose,commands,&at_target,limit,accel,1U)) {
                        g_source_align_rejected++;return;
                    }
                    if(station_storage_kind()){
                        if(at_target){g_storage_blocked_axis=1U;return;}
                        if(step!=turn)g_storage_short_steps++;
                        g_storage_blocked_axis=0U;
                    }
                } else {
                    if(!vision.pending || vision.request==7U ||
                       !station_observation_fresh(vision.observed_ms,now)) return;
                    if(!station_vision_target(pose,&vision) ||
                       !station_step_commands(pose,commands,&at_target,xy_limit,xy_accel,1U)) {
                        g_source_align_rejected++;return;
                    }
                    if(at_target){g_zone2_vision_at_target_count++;return;}
                }
            }
            if(!station_step_begin(can,0U,now)){
                pixel_trace->session_rejects++;g_source_align_rejected++;return;
            }
            s_station_body.anchor=pose->position;s_follow.start_yaw=pose->heading_deg;
            if(vision.pending && s_station_xy_steps<UINT32_MAX)s_station_xy_steps++;
            s_station_body.stream=!v9_observation.legacy || vision.pending;
            s_station_body.source_yaw_correction=!vision.pending;
            s_station_body.observed_ms=vision.pending?vision.observed_ms:s_station_body.ready_ms;
            g_zone2_vision_handoff_ms=now;g_zone2_vision_handoff_session=s_session;
            if (vision.pending && (vision.request==2U || vision.request==STATION_VISION_XY) &&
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
        if (!station_step_target(pose,request,g_source_align_direction,amount,STATION_STEP_DEG,0U) ||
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
    if (s_station_body.phase==STATION_BODY_FINAL_ZERO && observed && can->ready &&
        can->ack_generation==s_station_body.zero_generation && can->ack_mask==0x0FU &&
        can->tx_complete_mask==0x0FU && can->zero_confirmed &&
        quiet_since(pose,heading,can->zero_ack_ms)) {
        if (!ChassisAuto_Zone2ReleaseZero(ZONE2_RUN_ID,can->session,can->ack_generation)) {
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
            s_station_incoming=0U;pixel_arrival(now);
        }
        /* Also fence a pure HWT session which never admitted an XY request. */
        RegionDispatch_StationStopped(s_mission.station.ticket);
        taskENTER_CRITICAL();
        if(s_station_body.stream && s_stack_alignment.arrived &&
           s_stack_alignment.run==s_mission.station.ticket &&
           s_mission.station.kind==APP_ZONE2_STORAGE_STACK)
            s_stack_alignment.stopped_ms=now;
        if (s_station_body.stream || s_station_body.source_yaw_correction) {
            s_station_vision.pending=0U;
            g_source_align_chain_active=0U;
        }
        v9_cancel=1U;
        s_follow.active=0U;
        s_station_body.source_yaw_correction=0U;
        s_station_body.closing=0U;
        s_station_body.heading_ready=0U;
        s_station_body.ready_ms=now;
        s_station_body.phase=STATION_BODY_IDLE;
        g_source_body_step_state=3U;
        if (!s_station_body.restoring) g_source_align_command_seq++;
        taskEXIT_CRITICAL();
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
        if (!submit_zero(can)) {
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
    }
    if (s_station_body.stream || s_station_body.source_yaw_correction) {
        const uint16_t active_limit=s_station_body.stream?xy_limit:limit;
        const uint16_t active_accel=s_station_body.stream?xy_accel:accel;
        const int32_t active_delta=s_station_body.stream?xy_delta:delta;
        if(!v9_observation.legacy){
            if(!s_station_body.closing && !s_station_body.restoring){
                vision=station_vision_take();
                if(vision.pending && station_observation_fresh(vision.observed_ms,now) &&
                   (int32_t)(vision.observed_ms-s_station_body.observed_ms)>0){
                    s_station_body.observed_ms=vision.observed_ms;
                    if(vision.request==7U && pixel_turn==0.0f)s_station_body.closing=1U;
                    else {
                        v9_active=v9_selected;
                        if(++s_station_translation_epoch==0U)s_station_translation_epoch=1U;
                    }
                }
            }
            if(!s_station_body.closing && !V901_Batch(pose,commands,limit)){
                g_source_align_rejected++;s_station_body.closing=1U;
            }
        }else{
            if (!s_station_body.closing && !s_station_body.restoring) {
                const uint32_t stack=s_mission.station.kind==APP_ZONE2_STORAGE_STACK;
                const float tolerance=source?SOURCE_YAW_READY_DEG:Zone2_StationHeadingTolerance(s_mission.station.kind);
                const uint32_t yaw_ok=!source?1U:
                    fabsf(remainderf(s_station_body.nominal_yaw-s_live_map_heading_deg,360.0f))<=tolerance;
                vision=station_vision_take();
                if(vision.pending && station_observation_fresh(vision.observed_ms,now) &&
                   (!s_station_body.stream || (int32_t)(vision.observed_ms-s_station_body.observed_ms)>0)){
                    s_station_body.observed_ms=vision.observed_ms;
                    if(vision.request==7U){
                        if(yaw_ok){
                            s_station_body.closing=1U;
                            if(stack){
                                s_stack_alignment.run=s_mission.station.ticket;
                                s_stack_alignment.pose=vision.pose;s_stack_alignment.frame=vision.frame;
                                s_stack_alignment.observed_ms=vision.observed_ms;
                                s_stack_alignment.arrived=1U;
                            }
                        }else{
                            s_follow.goal=pose->position;s_follow.yaw=s_station_body.nominal_yaw;
                        }
                    }else{
                        s_station_body.source_yaw_correction=0U;s_station_body.stream=1U;
                        if(!station_vision_target(pose,&vision)){
                            s_station_body.closing=1U;g_source_align_rejected++;
                        }
                        if(++s_station_translation_epoch==0U)s_station_translation_epoch=1U;
                    }
                }
                if(s_station_body.stream && !s_station_body.closing &&
                   (!s_follow.active || (source && !station_horizon(pose)))){
                    g_source_align_rejected++;s_station_body.closing=1U;
                }
            }
            if (!source && s_station_body.stream && !s_station_body.closing) {
                /* Zero is a velocity request. Only an explicit request 7 ends tracking. */
                if(!V901_Batch(pose,commands,active_limit)){
                    g_source_align_rejected++;s_station_body.closing=1U;
                }
                at_target=0U;
            } else if (!s_station_body.closing &&
                !station_step_commands(pose,commands,&at_target,active_limit,active_accel,1U)) {
                /* Refused sweep/large residual: brake and request a fresh frame. */
                g_source_align_rejected++;s_station_body.closing=1U;
            }
            /* Only the final tracked goal or a safety refusal ends this session. */
            if(!s_station_body.closing && at_target){
                if(s_station_body.stream && s_mission.station.kind==APP_ZONE2_STORAGE_STACK)
                    s_stack_alignment.arrived=1U;
                s_station_body.closing=1U;
            }
        }
        at_target=1U;
        for (i=0U;i<4U;i++) {
            int32_t previous=s_station_body.last_raw[i],target=0,change;
            if (!s_station_body.closing) {
                target=(int32_t)commands[i].speed_raw;
                if (commands[i].direction!=g_chassis_forward_direction[i]) target=-target;
            }
            if ((target<0 && previous>0) || (target>0 && previous<0)) target=0;
            change=target-previous;
            if (change>active_delta) change=active_delta;
            if (change< -active_delta) change= -active_delta;
            target=previous+change;
            commands[i].address=(uint8_t)(i+1U);
            commands[i].direction=(uint8_t)(g_chassis_forward_direction[i]^(target<0));
            commands[i].speed_raw=(uint16_t)(target<0?-target:target);
            s_station_body.last_raw[i]=(int16_t)target;
            if (target) at_target=0U;
        }
        if (!ChassisAuto_Zone2SubmitAt(ZONE2_RUN_ID,s_session,can->ack_generation+1U,
                                      can->next_batch_ms,commands)) {
            fail(ZONE2_FAULT_BACKEND);
            return;
        }
#if APP_ZONE2_RADAR_NAV_ENABLE
        {
            const float heading=pose->heading_deg*ZONE2_DEG_TO_RAD;
            const float dx=s_station_body.target.x_mm-pose->position.x_mm;
            const float dy=s_station_body.target.y_mm-pose->position.y_mm;
            const float c=cosf(heading),s=sinf(heading);
            taskENTER_CRITICAL();
            if(!at_target){
                Pixel_Record(s_mission.station.ticket,PX_MOVE,now);
                pixel_trace->submitted++;
            }
            s_station_sample.tick=now;
            s_station_sample.session=s_session;
            s_station_sample.ticket=s_mission.station.ticket;
            s_station_sample.yaw_only=s_station_body.source_yaw_correction;
            s_station_sample.vision_ms=s_station_body.observed_ms;
            s_station_sample.right_decimm=(int32_t)lroundf(10.0f*(dx*s-dy*c));
            s_station_sample.forward_decimm=(int32_t)lroundf(10.0f*(dx*c+dy*s));
            s_station_sample.yaw_centideg=(int32_t)lroundf(100.0f*
                remainderf(s_station_body.nominal_yaw-s_live_map_heading_deg,360.0f));
            for(i=0U;i<4U;i++) {
                s_station_sample.command_raw[i]=s_station_body.last_raw[i];
                s_station_sample.measured_decirpm[i]=can->wheel_decirpm[i];
            }
            taskEXIT_CRITICAL();
        }
#endif
        if (s_station_body.closing && at_target) {
            s_station_body.zero_generation=can->ack_generation+1U;
            s_station_body.phase=STATION_BODY_FINAL_ZERO;
        } else g_source_body_step_submitted++;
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
        /* Confirm the final zero batch and fresh wheel standstill before release. */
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

static void wait_at_station(const ChassisZone2CanStatus *can,const FusionObservation *pose,
    const AppHeadingSource *heading,uint32_t observed,uint32_t now)
{
    uint32_t result,stamp;
    taskENTER_CRITICAL();
    result=s_mission.station_result;
    stamp=s_station_body.ready_ms;
    taskEXIT_CRITICAL();
    if (!result && s_mission.station.kind==APP_ZONE2_ROUGH &&
        s_station_fixed.ticket==s_mission.station.ticket && s_station_fixed.vision_sequence &&
        !SourceBodyStep_Busy() && !g_source_body_step_request) {
        if(!s_station_fixed.anchor_sequence) {
            uint32_t sequence;
            if(s_station_fixed.translation_epoch!=s_station_translation_epoch ||
               now-s_station_fixed.observation_ms>=2500U){fail(ZONE2_FAULT_SOURCE);return;}
            if(!observed || !can->feedback_ready || can->state!=CHASSIS_AUTO_IDLE)return;
            sequence=AppOdometry_RequestStationAnchor(s_schedule.run_id,s_schedule.start_id,
                VEHICLE_MAP_VERSION,can->power_epoch,s_mission.station.ticket,s_mission.station.cell,
                s_station_fixed.visual_heading,s_station_fixed.visual_offset_deg);
            if(!sequence){fail(ZONE2_FAULT_SOURCE);return;}
            s_station_fixed.anchor_sequence=sequence;s_station_fixed.request_ms=now;
        } else if(!AppZone2_RoughAnchorReady(s_mission.station.ticket) &&
                  now-s_station_fixed.request_ms>=2500U) {
            fail(ZONE2_FAULT_SOURCE);
        }
        return;
    }
    if (!result || SourceBodyStep_Busy()) {
        station_body_service(can,pose,heading,observed,now);
        return;
    }
    if (result==2U) {
        fail(ZONE2_FAULT_STATION);
        return;
    }
    if (result!=1U && result!=APP_ZONE2_STATION_ACTION_COMPLETE_UNVERIFIED) return;
    if(s_station_fixed.anchor_sequence) {
        AppMapStationAnchor a;AppOdometry_ReadStationAnchor(&a);
        if(a.sequence!=s_station_fixed.anchor_sequence || a.ticket!=s_mission.station.ticket ||
           a.run_id!=s_schedule.run_id || a.start_id!=s_schedule.start_id ||
           a.power_epoch!=can->power_epoch || a.map_version!=VEHICLE_MAP_VERSION ||
           a.cell!=s_mission.station.cell || a.state==4U ||
           (now-s_station_fixed.request_ms>=2500U &&
            (s_mission.station.kind!=APP_ZONE2_ROUGH || a.state!=3U))) {
            fail(ZONE2_FAULT_SOURCE);return;
        }
        if(a.state!=3U || !observed || !newer(pose->sample_ms,a.applied_ms))return;
    }
    if (!stamp || !observed || !can->feedback_ready ||
        can->state!=CHASSIS_AUTO_IDLE) return;
    if(!s_station_fixed.anchor_sequence) {
        FusionPoint aligned=s_station_fixed.aligned;
        if(s_station_fixed.source_side_departure) {
            const float radians=pose->heading_deg*ZONE2_DEG_TO_RAD;
            aligned.x_mm+=APP_ZONE2_SOURCE_SIDE_MM*sinf(radians);
            aligned.y_mm-=APP_ZONE2_SOURCE_SIDE_MM*cosf(radians);
        }
        if(s_station_fixed.ticket!=s_mission.station.ticket ||
           (pixel_trace->result!=2U && (!s_station_fixed.vision_run ||
           !s_station_fixed.vision_pose || !s_station_fixed.vision_sequence)) ||
           s_station_fixed.translation_epoch!=s_station_translation_epoch ||
           hypotf(pose->position.x_mm-aligned.x_mm,
                  pose->position.y_mm-aligned.y_mm)>s_config.position_tolerance_mm) {
            fail(ZONE2_FAULT_STATION);return;
        }
        /* Rough already committed its anchor before manipulating the load. */
        if(!s_station_fixed.source_side_departure && pixel_trace->result!=2U) {
            const uint32_t sequence=AppOdometry_RequestStationAnchor(s_schedule.run_id,s_schedule.start_id,
                VEHICLE_MAP_VERSION,can->power_epoch,s_mission.station.ticket,s_mission.station.cell,
                s_station_fixed.visual_heading,s_station_fixed.visual_offset_deg);
            if(!sequence){fail(ZONE2_FAULT_SOURCE);return;}
            s_station_fixed.anchor_sequence=sequence;s_station_fixed.request_ms=now;return;
        }
    }
    g_zone2_mission_trace.station[s_mission.station.leg-2U].end_ms=now;
    if(s_mission.station.kind==APP_ZONE2_SOURCE)g_region_source_departure_prepare_ms=now_ms();
#if APP_ZONE2_NAV_MOTION_ENABLE
    s_station_departure_pending=1U;
#endif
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
    uint32_t index=s_schedule.leg;
#if APP_ZONE2_RADAR_NAV_ENABLE
    /* The first path may include both the scanner and the raw station. */
    if(s_schedule.qr_returning || !s_schedule.route.completed_legs)return 0U;
    index+=s_schedule.route.completed_legs-1U;
#endif
    if(index<1U || index>6U || !s_trajectory.section_count)return 0U;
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
    if(!s_station_incoming) {
        if(remaining>VEHICLE_STATION_PREPARE_DISTANCE_MM || !scan_has_code())return 0U;
        if(last_turn!=0xffffffffU && s_section<last_turn)return 0U;
        if(!offer_station(now,pose,index,1U)){fail(ZONE2_FAULT_STATION);return 1U;}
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
    pixel_clock_running=0U;
    g_pixel_ready_ms[station.leg-2U]=0U;
    pixel_trace=&g_pixel_trace[station.leg-2U];
    g_visual_clearance_conflicts[station.leg-2U]=0U;
    memset((void *)pixel_trace,0,sizeof(PixelTrace));
    pixel_trace->ticket=station.ticket;pixel_trace->prepare_ms=now;
    memset(&ring_ref,0,sizeof(ring_ref));
    pixel_started=pixel_expired=pixel_safe=0U;pixel_turn=0.0f;v9_cancel=1U;
    memset(&v9_observation,0,sizeof(v9_observation));
    memset(&s_station_vision,0,sizeof(s_station_vision));
    s_station_vision_last_pose=s_station_vision_last_frame=0U;
    memset(&s_station_fixed,0,sizeof(s_station_fixed));
    memset(&s_stack_alignment,0,sizeof(s_stack_alignment));
    s_image_count=s_follow.active=0U;
    s_station_xy_steps=s_station_xy_grade=0U;
    g_storage_blocked_axis=g_storage_short_steps=g_storage_clearance_passes=0U;
    s_mission.receipt_count=0U;
    s_mission.station_result=0U;
    s_station_body.anchor=pose->position;
    s_station_body.nominal_yaw=leg.goal_heading_deg;
    s_station_body.heading_ready=0U;
    s_station_body.ready_ms=pose->sample_ms;
    g_zone2_mission_trace.station[station.leg-2U].start_ms=now;
    s_station_incoming=early;
    if(!early){pixel_arrival(now);s_station_body.ready_ms=now;g_zone2_phase=ZONE2_STATION_WAIT;}
    taskEXIT_CRITICAL();
    return 1U;
}
#endif

static void restart_settled_heading(ChassisZone2CanStatus *can,
    const FusionObservation *pose,const FusionMotionVector *endpoint,uint32_t now)
{
    ChassisAutoStatus backend;ChassisZone2CanStatus started;
    /* Caller already has real acknowledged STOP and fresh standstill evidence. */
    if(s_schedule.phase!=ZONE2_SCHEDULE_ACTIVE || s_schedule.session!=s_session)return;
#if APP_ZONE2_MISSION_ENABLE
    {
        const FusionPoint target={endpoint->x,endpoint->y};
        const float yaw=endpoint->yaw/ZONE2_DEG_TO_RAD;
        /* The on-route parking correction uses the planned position budget.
         * Station vision steps keep their additional travel reserve. */
        const uint32_t parking=return_terminal_section();
        const float reserve=parking?0.0f:STATION_SWEEP_RESERVE_MM;
        if((parking || !s_schedule.route.visited_mask) &&
           (!station_step_clear(pose->position,target,s_live_map_heading_deg,yaw,reserve) ||
            (parking && !station_step_clear(pose->position,target,pose->heading_deg,yaw,reserve)))) return;
    }
#endif
    if(!ChassisAuto_Zone2ReleaseCompleted(ZONE2_RUN_ID,can->session))return;
    if(!ChassisAuto_ReadStatus(&backend) || backend.active ||
       !ChassisAuto_Zone2Begin(ZONE2_RUN_ID,backend.session)){
        fail(ZONE2_FAULT_BACKEND);return;
    }
    ChassisAuto_Zone2Read(&started);
    if(started.power_epoch!=s_power_epoch){fail(ZONE2_FAULT_BACKEND);return;}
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
#if ZONE2_STATION_HANDOFF
    if(station_uses_visual_handoff()) {
        if(!station_terminal_clear(pose,&endpoint)) {
            reference_fault(__LINE__);
            return;
        }
    } else
#endif
    if(!(hypotf(pose->position.x_mm-endpoint.x,pose->position.y_mm-endpoint.y)<=
        s_config.position_tolerance_mm)) {
        reference_fault(__LINE__);return;
    }
    if(!(fabsf(remainderf(s_live_map_heading_deg-endpoint.yaw/ZONE2_DEG_TO_RAD,360.0f))<=
         (radar_station()?radar_arrival_heading_deg():2.0f)) ||
       (return_terminal_section() && !return_pose_inside(pose))) {
        restart_settled_heading(can,pose,&endpoint,now);return;
    }
    pose->stopped=1U;
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_RADAR_NAV_ENABLE
    const uint32_t arriving_leg=s_schedule.leg;
    const uint32_t returning_qr=s_schedule.qr_returning;
#endif
    if (!Zone2NavSchedule_Arrive(&s_schedule,s_session,true,pose,now)) {
        fail(ZONE2_FAULT_PATH);
        return;
    }
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_RADAR_NAV_ENABLE
    if(returning_qr || (arriving_leg<=1U && s_schedule.leg==2U)) {
        taskENTER_CRITICAL();
        s_qr_window_open=0U;
        taskEXIT_CRITICAL();
    }
    if(!APP_ZONE2_CHASSIS_ONLY && s_schedule.leg==arriving_leg) {
        release_to_prepare(can);
        return;
    }
    if(arriving_leg<=1U && s_schedule.leg==2U) {
        if(!APP_ZONE2_CHASSIS_ONLY && !scan_has_code()) {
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
    /* Includes arrivals with no terminal trim and the final start area. */
    if(!APP_ZONE2_CHASSIS_ONLY &&
       (s_schedule.leg>=2U || s_schedule.phase==ZONE2_SCHEDULE_DONE) &&
       !CarrierPwm_SetTravel(0U)){
        fail(ZONE2_FAULT_STATION);
        return;
    }
    if (APP_ZONE2_CHASSIS_ONLY) {
        if (s_schedule.phase==ZONE2_SCHEDULE_DONE) finish_navigation();
        else release_to_prepare(can);
    } else if (s_schedule.leg==1U) {
#if APP_ZONE2_RADAR_NAV_ENABLE
        release_to_prepare(can);
#else
        taskENTER_CRITICAL();
        g_zone2_mission_trace.scan_start_ms=now;
        g_zone2_phase=ZONE2_QR_WAIT;
        taskEXIT_CRITICAL();
#endif
    } else if (s_schedule.phase==ZONE2_SCHEDULE_DONE) {
        finish_navigation();
    } else if (!ChassisAuto_Zone2ReleaseCompleted(ZONE2_RUN_ID,can->session)) {
        fail(ZONE2_FAULT_BACKEND);
    } else if(s_station_incoming && s_mission.station.leg==s_schedule.leg) {
        s_station_incoming=0U;s_station_body.ready_ms=now;pixel_arrival(now);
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
    taskENTER_CRITICAL();
    if (g_boot_app_init_done==1U && g_zone2_phase==ZONE2_IDLE && !s_start_request) {
        uint32_t zone=RadarZoneSwitch_Lock();
        if ((zone==1U || zone==2U) && V9_MapReady(zone)) {
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_NAV_MOTION_ENABLE
            if(!App_HeadingStartZero(now_ms())) {
                RadarZoneSwitch_Unlock();
                taskEXIT_CRITICAL();
                return;
            }
#endif
            v9_locked=1U;s_zone_locked=zone;
#if APP_ZONE2_MISSION_ENABLE
            g_zone2_mission_trace.key_ms=now_ms();
#endif
            s_start_request=1U;
        } else if (zone) RadarZoneSwitch_Unlock();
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
        && !(!APP_ZONE2_CHASSIS_ONLY && g_zone2_phase==ZONE2_STATION_WAIT &&
             SourceBodyStep_WheelWindow())
#endif
        ) return 0U;
    ChassisAuto_Zone2Read(&can);
    return can.session==s_session && sources(&can,&now,&map,&heading)==ZONE2_POSE_OK;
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
    Zone2PoseRejection pose_rejection;
    uint32_t now=now_ms(), observed;

    BootReady_BeepStep();

    if (g_zone2_phase==ZONE2_IDLE) {
        taskENTER_CRITICAL();
        if (s_start_request) {
            s_start_request=0U;
            s_begin_ms=now;
            g_zone2_phase=ZONE2_WAIT_READY;
        }
        taskEXIT_CRITICAL();
#if APP_ZONE2_MISSION_ENABLE
        if(g_zone2_phase==ZONE2_WAIT_READY && !APP_ZONE2_CHASSIS_ONLY && !CarrierPwm_SetTravel(1U)){
            fail(ZONE2_FAULT_STATION);
            return;
        }
#endif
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
        if (!g_chassis_auto_active) stop_failed_navigation();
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
        if (!APP_ZONE2_CHASSIS_ONLY && s_startup_axes_started && g_startup_axes_state>=5U) {
            fail(ZONE2_FAULT_HEALTH); return;
        }
        if (g_can_test_result==1U && g_safety_ready && s_zone_locked &&
            !g_rtos_fault && !g_safety_fault && !g_can_ctrl_fault_latched) {
            /* Prime opens real wheel feedback while the chassis is inactive. */
            if (!s_primed) {
                if (!ChassisAuto_Zone2Prime(ZONE2_RUN_ID)) {
                    fail(ZONE2_FAULT_BACKEND);
                    return;
                }
                s_primed=1U;
            }
            if (!APP_ZONE2_CHASSIS_ONLY) {
                if (!s_startup_axes_started) {
                    if (!StartupAxes_Begin()) { fail(ZONE2_FAULT_HEALTH); return; }
                    s_startup_axes_started=1U;
                }
#if !APP_ZONE2_RADAR_NAV_ENABLE
                if (!StartupAxes_Holding()) return;
#if APP_ZONE2_MISSION_ENABLE
                {
                    uint32_t ready=RegionDispatch_StartupReferencesReady();
                    if(ready==2U){fail(ZONE2_FAULT_HEALTH);return;}
                    if(ready!=1U)return;
                }
#endif
#endif
            }
#if APP_ZONE2_RADAR_NAV_ENABLE
            /* Queue deployment and scanning with the arm startup still running.
             * The radar owner waits for its link and servo settle before scanning. */

            if (VEHICLE_RADAR_SCAN_ENABLE && !s_radar_configured)
                s_radar_configured=RadarObserver_ConfigureCompetition((uint8_t)s_zone_locked);
            if (VEHICLE_RADAR_SCAN_ENABLE && !s_radar_configured) return;
#endif
            if (!Zone2NavSchedule_Start(&s_schedule,ZONE2_RUN_ID,(uint8_t)s_zone_locked,
                VEHICLE_MAP_VERSION,true,&s_config,2000.0f)) {
                if(!APP_ZONE2_CHASSIS_ONLY)StartupAxes_Cancel();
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
    pose_rejection=observation(&can,now,&pose,&heading);
    observed=pose_rejection==ZONE2_POSE_OK;
    if (observed) now=pose.now_ms;
#if APP_ZONE2_MISSION_ENABLE
#if !APP_ZONE2_RADAR_NAV_ENABLE
    if (g_zone2_phase==ZONE2_QR_WAIT) {
        if (!current_map()) { fail(ZONE2_FAULT_PATH); return; }
        wait_at_scan(&can,&pose,&heading,observed,now);
        return;
    }
#endif
    if (g_zone2_phase!=ZONE2_STATION_WAIT)
#endif
        schedule_phase=Zone2NavSchedule_Poll(&s_schedule,observed?&pose:0,now);
#if APP_ZONE2_MISSION_ENABLE
    else schedule_phase=s_schedule.phase;
    if (!APP_ZONE2_CHASSIS_ONLY &&
        (g_zone2_phase==ZONE2_STATION_WAIT || g_zone2_phase==ZONE2_PREPARE) &&
        RegionDispatch_SourceDepartureCommitted()) {
        g_zone2_departure_prepare.leg=s_schedule.leg;
        g_zone2_departure_prepare.app_phase=g_zone2_phase;
        g_zone2_departure_prepare.schedule_phase=schedule_phase;
        g_zone2_departure_prepare.pose_rejection=pose_rejection;
        g_zone2_departure_prepare.can_guard_ready=g_can_guard_ready;
        g_zone2_departure_prepare.path_error=s_schedule.error;
#if APP_ZONE2_RADAR_NAV_ENABLE
        g_zone2_departure_prepare.last_reply_sequence=s_schedule.path.request_sequence;
        g_zone2_departure_prepare.last_reply_start=s_schedule.path.start;
        g_zone2_departure_prepare.last_reply_goal=s_schedule.path.goal;
        g_zone2_departure_prepare.last_reply_status=s_schedule.path.status;
        g_zone2_departure_prepare.path_retries=s_schedule.path_retries;
#endif
        g_zone2_departure_prepare.ms=now;
    }
    if (!APP_ZONE2_CHASSIS_ONLY && g_zone2_phase==ZONE2_STATION_WAIT) {
        if (!current_map()) { fail(ZONE2_FAULT_PATH); return; }
        wait_at_station(&can,&pose,&heading,observed,now);
        return;
    }
#endif
    if (schedule_phase==ZONE2_SCHEDULE_FAILED) {
        fail(ZONE2_FAULT_PATH);
        return;
    }
    if (g_zone2_phase==ZONE2_PREPARE && observed && schedule_phase==ZONE2_SCHEDULE_READY &&
        g_can_guard_ready==1U) {
        pose.identity=s_schedule.plan.input.identity;
#if APP_ZONE2_NAV_MOTION_ENABLE
#if APP_ZONE2_RADAR_NAV_ENABLE
        if (!Zone2NavPath_ReturnStopValid(&s_schedule.route,&s_schedule.plan) ||
            !Zone2MotionReference_PrepareRoute(&s_schedule.plan,&s_trajectory,&s_schedule.route) ||
            !s_trajectory.section_count || s_trajectory.section_count>ZONE2_MOTION_SECTION_COUNT
#if APP_ZONE2_MISSION_ENABLE
            || (s_schedule.leg>=2U && !s_schedule.route.visited_mask &&
                !Zone2MotionReference_PrepareDeparture(&s_schedule.plan,
                &s_trajectory,pose.position,s_live_map_heading_deg,pose.heading_deg))
#endif
            ) {
            reference_fault(__LINE__);
            return;
        }
#else
        uint32_t expected_sections,attempt,reference_ready=0U;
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
            if (Zone2MotionReference_PrepareRoute(&s_schedule.plan,&s_trajectory,&s_schedule.route) &&
                s_trajectory.section_count==expected_sections) {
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
#endif
        s_endpoint_recovery=0U;s_section=0U;g_station_turn_started_ms=0U;
        s_station_stop=0U;
        g_zone2_reference_status=FUSION_TURN_START;
#else
        g_zone2_reference_status=FusionReference_Step(&s_schedule.plan,&s_reference,&pose,&desired);
        if (g_zone2_reference_status!=FUSION_TURN_START) {
            reference_fault(__LINE__);
            return;
        }
#endif
#if APP_ZONE2_MISSION_ENABLE
        if(!APP_ZONE2_CHASSIS_ONLY && !CarrierPwm_SetTravel(1U)){
            fail(ZONE2_FAULT_STATION);
            return;
        }
#endif
        if (!ChassisAuto_ReadStatus(&backend) || backend.active ||
#if APP_ZONE2_MISSION_ENABLE && APP_ZONE2_NAV_MOTION_ENABLE
            !(s_station_departure_pending ?
                ChassisAuto_Zone2BeginStationDeparture(ZONE2_RUN_ID,backend.session) :
                ChassisAuto_Zone2Begin(ZONE2_RUN_ID,backend.session))) {
#else
            !ChassisAuto_Zone2Begin(ZONE2_RUN_ID,backend.session)) {
#endif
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
#if APP_ZONE2_RADAR_NAV_ENABLE
        if(!g_zone2_mission_trace.navigation[s_schedule.leg].start_ms)
#endif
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
        uint32_t endpoint_ready=0U,station_ready=0U,fast_line=0U,qr_wait=0U;
#if !APP_ZONE2_MISSION_ENABLE
        uint32_t stalled=0U;
#endif
        if (!observed) {
            fail(ZONE2_FAULT_SOURCE);
            return;
        }
#if APP_ZONE2_MISSION_ENABLE
#if APP_ZONE2_RADAR_NAV_ENABLE
        observe_qr_edge(&pose);
#endif
        if(g_zone2_phase==ZONE2_ZERO && (s_station_departure_pending
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_LOCAL_ASTAR && !APP_MOTOR_OFFLINE_ONLY
            || (VEHICLE_RADAR_SCAN_ENABLE && s_schedule.leg==0U && !s_radar_stow_requested && !s_endpoint_recovery)
#endif
            )) {
            s_station_departure_pending=0U;
            start_section(can.next_batch_ms);
            motion_batch(&can,&pose);
            return;
        }
        if(!APP_ZONE2_CHASSIS_ONLY && g_zone2_phase!=ZONE2_ZERO && approach_service(&pose,now)) {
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
                if (!Zone2MotionReference_Sample(&s_trajectory,s_section,duration,&endpoint)) {
                    reference_fault(__LINE__);
                    return;
                }
                fast_line=(int32_t)(now-s_section_ms)>=duration &&
                    line_before_stationary_radar_turn();
                if(fast_line) {
                    endpoint_error=hypotf(pose.position.x_mm-endpoint.x,pose.position.y_mm-endpoint.y)/
                        s_config.position_budget_mm;
                    if(!(endpoint_error<=FLT_MAX)) {
                        reference_fault(__LINE__);
                        return;
                    }
                } else if(!section_error(&pose,&endpoint,&endpoint_error)) {
                    reference_fault(__LINE__);
                    return;
                }
                endpoint_ready=1U;
                station_ready=g_zone2_phase==ZONE2_SECTION_ZERO &&
                    s_trajectory.sections[s_section].terminal && endpoint_error<=1.0f &&
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_MISSION_ENABLE
                    !s_schedule.qr_returning &&
#endif
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_LOCAL_ASTAR && !APP_MOTOR_OFFLINE_ONLY
                    (!radar_station() || fabsf(s_live_map_yaw_rate_dps)<=s_config.stop_omega_deg_s) &&
#endif
                    (!return_terminal_section() || (measured_quiet(&pose) &&
                        return_pose_inside(&pose)));
#if !APP_ZONE2_MISSION_ENABLE
                /* Inside the endpoint band, wait at zero for standstill evidence. */
                if (endpoint_error<=1.0f) s_section_progress_started=0U;
                else stalled=section_stalled(&pose,endpoint_error);
            } else if (s_section_progress_started) {
                stalled=pose.now_ms-s_section_progress_ms>=ZONE2_SECTION_PROGRESS_MS;
#endif
            }
        }
        if(fast_line && g_zone2_phase==ZONE2_SECTION_ZERO) {
            if(can.ack_generation!=s_generation || can.ack_mask!=0x0FU ||
               can.tx_complete_mask!=0x0FU) {
                fail(ZONE2_FAULT_BACKEND);
                return;
            }
            if(s_line_zero_pending) {
                s_line_zero_ack_ms=can.reply_ms[3];
                s_line_zero_pending=0U;
            }
            if(endpoint_error>1.0f) {
                g_zone2_phase=ZONE2_TRACK;
            } else if(line_zero_wheels_observed(&can,now) &&
                      quiet_since(&pose,&heading,s_line_zero_ack_ms)) {
                s_section++;
                start_section(can.next_batch_ms);
            }
        }
        /* A station STOP has its own measured standstill check after the STOP ACK. */
        if (!fast_line && (g_zone2_phase==ZONE2_ZERO || endpoint_ready) && g_zone2_phase!=ZONE2_TRACK &&
             can.ack_generation && can.ack_mask==0x0FU && can.tx_complete_mask==0x0FU &&
             (station_ready || (can.zero_confirmed && quiet_since(&pose,&heading,can.zero_ack_ms)))) {
            if (g_zone2_phase==ZONE2_SECTION_ZERO) {
                if (can.ack_generation!=s_generation) {
                    fail(ZONE2_FAULT_BACKEND);
                    return;
                }
                if (endpoint_error>1.0f || (return_terminal_section() &&
                    !return_pose_inside(&pose))) {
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
#if APP_ZONE2_RADAR_NAV_ENABLE && APP_ZONE2_MISSION_ENABLE
                qr_wait=qr_stop_waits_for_code();
#endif
                if (s_trajectory.sections[s_section].terminal && !qr_wait) {
                    if (!ChassisAuto_RequestStop()) {
                        fail(ZONE2_FAULT_BACKEND);
                        return;
                    }
                    s_station_stop=1U;

                    g_zone2_phase=ZONE2_STOP;
                    return;
                }
                if(!qr_wait) s_section++;
            }
            if(!qr_wait) start_section(can.next_batch_ms);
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
