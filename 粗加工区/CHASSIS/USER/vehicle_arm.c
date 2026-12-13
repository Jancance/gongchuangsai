#include "vehicle_arm.h"
#include "stage3_cycle.h"
#include "app_config.h"
#include "region_dispatch.h"
#include "startup_axes.h"
#include "dm_can2.h"
#include "gripper.h"
#include "carrier_pwm.h"
#include "carrier_config.h"
#include "lift_ruler_adapter.h"
#include "can.h"
#include "power.h"
#include "safety.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>
volatile uint32_t g_vehicle_arm_state=0U,g_vehicle_arm_cause=0U;
volatile uint32_t g_vehicle_arm_dm_owned=0U,g_vehicle_arm_axis_owned=0U;
volatile float g_vehicle_lift_current_deg=0.0f;
volatile uint32_t g_vehicle_lift_feedback_valid=0U;
volatile uint32_t g_vehicle_lift_reference_valid=VEHICLE_LIFT_REFERENCE_VALID;
volatile uint32_t g_vehicle_arm_stop_pending=0U,g_vehicle_arm_stop_result=0U;
#if !APP_MOTOR_OFFLINE_ONLY
static VehicleArmRow s_row;
static uint32_t s_begin,s_phase,s_item,s_samples,s_wait,s_cycle,s_stall_active,s_stall_ms,s_flags,s_did_move;
static float s_goal,s_before,s_current;
static uint8_t s_address,s_options,s_move[15];
static CanRxMsg s_rx;
#endif
extern volatile uint32_t g_dm_integrated_owner;
extern void StartupAxes_SetExtensionHoldTarget(float target);
uint32_t VehicleArm_Busy(void){return g_vehicle_arm_state==1U;}
static uint32_t VehicleSourceParallel_Owns(void);
static void VehicleSourceParallel_Cancel(void);
static void VehicleSourceParallel_Service(void);
static void arm_fail(uint32_t why)
{
 if(g_extension_cal_state==1U || g_extension_cal_state==2U){g_extension_cal_state=4U;g_extension_cal_cause=why;}
 g_vehicle_arm_stop_pending=g_vehicle_arm_axis_owned;if(g_vehicle_arm_state!=3U || !g_vehicle_arm_cause)g_vehicle_arm_cause=why;g_vehicle_arm_state=3U;g_dm_jog_request=3U;
 StartupAxes_Cancel();
}
void VehicleArm_Cancel(void)
{if(VehicleSourceParallel_Owns()){VehicleSourceParallel_Cancel();return;}arm_fail(2U);}
#if !APP_MOTOR_OFFLINE_ONLY
static uint32_t query(uint8_t command,uint8_t n)
{uint8_t q[2]={command,0x6b};return VehicleArm_Exchange(s_address,q,2U,n,&s_rx)==1U;}
static uint32_t position(void)
{
    uint32_t raw;
    if(!query(0x36,7U) || s_rx.Data[1]>1U)return 0U;
    raw=((uint32_t)s_rx.Data[2]<<24)|((uint32_t)s_rx.Data[3]<<16)|((uint32_t)s_rx.Data[4]<<8)|s_rx.Data[5];
    s_current=(s_rx.Data[1]?-1.0f:1.0f)*(float)raw/((s_address==6U && (s_options&0x80U))?100.0f:10.0f);
    if(s_address==5U){g_vehicle_lift_current_deg=s_current;g_vehicle_lift_feedback_valid=1U;}
    return 1U;
}
#endif
#include "chassis_auto_test.h"
#include "extension_calibration.inc"
extern volatile uint32_t g_vm_test_request,g_safety_ready,g_safety_fault,g_rtos_fault;
extern volatile uint32_t g_can_test_result,g_can_guard_ready,g_can_ctrl_fault_latched,g_chassis_auto_active;
static uint32_t SingleTeach_ReferencesReady(void)
{return g_lift_ruler_controller.top_valid && !g_lift_ruler_cause && g_lift_ruler_state==4U &&
 g_startup_axes_state==4U && !g_startup_axes_cause && g_extension_home_reference_valid &&
 g_extension_hold_confirmed && g_vm_test_request==1U && !g_safety_fault && !g_rtos_fault && !g_can_ctrl_fault_latched;}
#if !APP_MOTOR_OFFLINE_ONLY
static float SingleTeach_TopDeg(void)
{return (float)g_lift_ruler_controller.top_position_raw/(float)g_lift_ruler_controller.top_scale;}
#endif
static uint32_t Low_Busy(void);
static uint32_t Low_LegacyDeparture(void);
static uint32_t Low_ObserveReturnSettling(void);
#if !APP_MOTOR_OFFLINE_ONLY
static uint32_t Low_CompetitionPickActive(void);
static uint32_t S3_StationTrayPickupOwned(void);
static uint32_t S3_StationWorkOwned(void);
#endif
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
static uint32_t SC_SidePreparePickup(void);
static uint32_t SC_SideReadyForPickup(void);
static void SC_SidePickupReleased(uint32_t now);
static void SC_SideBroadcastFailed(uint32_t mailbox_submitted);
static uint32_t SC_SideStagingFailed(void);
static uint32_t SC_SideBroadcastNotSubmitted(void);
#endif
#include "vehicle_source_parallel.inc"
#include "integration10_complete.inc"
#include "stage2_fast_cycle.inc"
#include "source_stage2_backend.inc"

void VehicleArm_SourceParallelMonitorService(void)
{
#if !APP_MOTOR_OFFLINE_ONLY
 uint32_t bit,k,node,flags,speed,reason=0U;
 VSP_Axis *a;SPF_Group *g;
 if(vsp_watch_stop_mask){
  for(bit=1U;bit<=4U;bit<<=1)if((vsp_watch_stop_mask&bit) && VSP_Stop(NULL,bit))vsp_watch_stop_mask&=~bit;
  return;
 }
 if(!vsp_watch_mask)return;
 if(g_it_cause || g_low_fault || g_stage3_fault || g_safety_fault || g_rtos_fault || g_can_ctrl_fault_latched){
  vsp_watch_stop_mask=vsp_watch_mask|SPF_DM;vsp_watch_mask=0U;return;
 }
 /* One background transaction per service; moving current axes use their
  * normal poll path. Snapshot metadata survives unrelated axis commands. */
 for(k=0U;k<2U;k++){
  vsp_watch_cursor=(vsp_watch_cursor+1U)%2U;
  bit=vsp_watch_cursor==0U?SPF_EXT:SPF_LIFT;
  if(vsp_watch_mask&bit)break;
 }
 if(k==2U)return;
 k=vsp_watch_cursor;node=k==0U?6U:5U;a=&vsp_watch_axis[k];g=&vsp_watch_group[k];
 /* A timed pickup can hand off while Z is still descending. Keep the travel
  * window until this command has actual height confirmation. */
 const uint32_t confirmed_z=node==5U && VSP_PickZHeightConfirmed(g);
 const uint32_t station_descent_z=node==5U && vsp_watch_station_descent_z;
 if(a->phase==0U){
  if(!VSP_Query((uint8_t)node,0x3aU,3U))return;
  flags=s_rx.Data[1];a->flags=flags;g_vsp_watch_samples++;
  if(!(flags&1U))reason=SPF_POLL_AXIS_DISABLED;
  else if(flags&8U)reason=SPF_POLL_AXIS_PROTECT;
  else if(flags&4U){
   if(node==5U)reason=SPF_POLL_Z_STALL;
   else if(!a->stall_active){a->stall_active=1U;a->stall_ms=(uint32_t)xTaskGetTickCount();}
   else if((uint32_t)xTaskGetTickCount()-a->stall_ms>=SOURCE_EXTENSION_STALL_CONFIRM_MS)
    reason=SPF_POLL_EXT_STALL_TIMEOUT;
  }else a->stall_active=0U;
  a->phase=1U;
 }else if(a->phase==1U){
  if(!VSP_Position((uint8_t)node,a))return;
  if(confirmed_z){
   if(!VSP_PickZReachedHeight(a))reason=SPF_POLL_POSITION_WINDOW;
  }else if(station_descent_z){
   if(!VSP_StationHeightReached(a))reason=SPF_POLL_POSITION_WINDOW;
  }else if(a->current<fminf(a->before,a->goal)-vsp_watch_corridor[k] ||
           a->current>fmaxf(a->before,a->goal)+vsp_watch_corridor[k])reason=SPF_POLL_POSITION_WINDOW;
  a->phase=2U;
 }else{
  if(!VSP_Query((uint8_t)node,0x35U,5U))return;
  speed=((uint32_t)s_rx.Data[2]<<8)|s_rx.Data[3];
  if(s_rx.Data[1]<=1U && !speed && (a->flags&0x0dU)==1U &&
    (confirmed_z || station_descent_z || fabsf(a->current-a->goal)<=(node==6U?
     (g->command.goal.extension_mm==0.0f?SOURCE_EXTENSION_ZERO_DONE_DEG:SOURCE_EXTENSION_DONE_DEG):
     (g->command.lift_limit_pulses==SPF_STAGE3_MAX_LIFT_PULSES?22.5f:SOURCE_TOP_TOLERANCE_DEG))))vsp_watch_mask&=~bit;
  a->phase=0U;
 }
 if(reason){
  VSP_PollFailure(g,bit,node,reason,a,a->flags);
  g_vsp_watch_fault=reason;g_vsp_watch_fault_sequence=g->command.sequence;
  vsp_watch_stop_mask=vsp_watch_mask|SPF_DM;
  if(vsp_owned)vsp_watch_stop_mask|=vsp_group.command.axes_mask;
  vsp_watch_mask=0U;
  it_fail(8U);
  (void)ChassisAuto_RequestStop();
 }
#endif
}

uint32_t VehicleArm_Begin(const VehicleArmRow *row,uint32_t item)
{
#if APP_MOTOR_OFFLINE_ONLY
    (void)row;(void)item;return 0U;
#else
    if(!row || VehicleArm_Busy() || !StartupAxes_Holding())return 0U;
    s_row=*row;s_item=item;s_phase=s_samples=s_wait=s_stall_active=s_did_move=0U;s_cycle=0U;
    s_begin=(uint32_t)xTaskGetTickCount();g_vehicle_arm_cause=0U;
    g_vehicle_arm_state=1U;return 1U;
#endif
}
void VehicleArm_Service(void)
{
#if !APP_MOTOR_OFFLINE_ONLY
    uint32_t now=(uint32_t)xTaskGetTickCount(),pulse,units,speed;
    float target,delta;uint8_t q[5]={0xf3,0xab,1,0,0x6b};
    if(VehicleSourceParallel_Owns()){VehicleSourceParallel_Service();return;}
    if(g_vehicle_arm_stop_pending==5U || g_vehicle_arm_stop_pending==6U) {
        const uint8_t stop[4]={0xfe,0x98,0,0x6b};
        g_vehicle_arm_stop_result=VehicleArm_Exchange((uint8_t)g_vehicle_arm_stop_pending,stop,4U,3U,&s_rx);
        /* STOP is idempotent. Keep retrying until a positive driver ACK;
         * dropping the pending flag on timeout would leave a powered axis moving. */
        if(g_vehicle_arm_stop_result==1U && s_rx.Data[1]==2U)g_vehicle_arm_stop_pending=0U;
        else if(g_vehicle_arm_stop_result==1U)g_vehicle_arm_stop_result=8U;
        return;
    }
    if(!VehicleArm_Busy())return;
    if(g_extension_cal_state==1U || g_extension_cal_state==2U){ExtensionCalibration_Service();return;}
    if(!StartupAxes_Holding() || (VEHICLE_AXIS_TIMEOUT_MS && now-s_begin>=VEHICLE_AXIS_TIMEOUT_MS)){arm_fail(3U);return;}
    if(s_row.op==2U) {
        if(!s_phase) {
            if(!(s_row.target>=0 && s_row.target<=180 && s_row.speed>0 && s_row.speed<=300)){arm_fail(4U);return;}
            g_vehicle_arm_dm_owned=g_dm_integrated_owner=1U;
            g_dm_point_enable=1U;g_dm_posvel_speed_deg_s=s_row.speed;
            g_dm_pick_target_deg=g_dm_place_target_deg=s_row.target;
            g_dm_jog_request=s_row.target>=g_dm_can2_logical_position_deg?4U:5U;
            s_cycle=g_dm_can2_read_cycle;s_phase=1U;return;
        }
        if(g_dm_jog_state==8U && g_dm_jog_result!=2U){arm_fail(5U);return;}
        if(g_dm_can2_read_cycle!=s_cycle && g_dm_jog_state==7U && g_dm_jog_result==1U &&
           g_dm_posvel_holding && now-g_dm_can2_feedback_tick<100U &&
           fabsf(g_dm_can2_logical_position_deg-s_row.target)<=3.0f) {
            g_vehicle_arm_dm_owned=0U;g_vehicle_arm_state=2U;
        }return;
    }
    if(s_row.op==4U || s_row.op==5U || s_row.op==6U) {
        if(!s_phase) {
            if(s_row.op==4U && !jiazhua(s_row.target)){arm_fail(4U);return;}
            if(s_row.op==5U) {
                target=s_row.target;
                if(target==-2.0f)target=s_item==0?VEHICLE_CARRIER_SLOT1_DEG:(s_item==1?VEHICLE_CARRIER_SLOT2_DEG:VEHICLE_CARRIER_SLOT3_DEG);
                if(!(target>=0 && target<=270)){arm_fail(4U);return;}
                pulse=CARRIER_PULSE_MIN_US+(uint32_t)(target*(CARRIER_PULSE_MAX_US-CARRIER_PULSE_MIN_US)/270.0f+0.5f);
                if(!CarrierPwm_Write(pulse)){arm_fail(4U);return;}
            }
            s_wait=now;s_phase=1U;
        }
        if(now-s_wait>=s_row.settle_ms)g_vehicle_arm_state=2U;
        return;
    }
    if(s_row.op!=1U && s_row.op!=3U){arm_fail(4U);return;}
    if(s_phase==0U) {
        if(s_row.op==1U) {
            s_address=5U;
            if(g_vehicle_lift_reference_valid!=1U || !(s_row.target>=0 && s_row.target<=VEHICLE_LIFT_MAX_TARGET_PULSES))
            {g_vehicle_arm_axis_owned=5U;(void)position();arm_fail(6U);return;}
            s_goal=VEHICLE_LIFT_TOP_DEG+VEHICLE_LIFT_DOWN_SIGN*s_row.target*360.0f/3200.0f;
        } else {
            s_address=6U;
            if(!(s_row.target>=0 && s_row.target<=50)){arm_fail(4U);return;}
            s_goal=STARTUP_EXTENSION_ZERO_DEG+STARTUP_EXTENSION_EXTEND_SIGN*s_row.target*VEHICLE_EXTENSION_PULSES_PER_MM*360.0f/3200.0f;
        }
        if(!(s_row.speed>0 && s_row.speed<=(s_address==5U?VEHICLE_LIFT_RPM:VEHICLE_EXTENSION_RPM))){arm_fail(4U);return;}
        g_vehicle_arm_axis_owned=s_address;
        if(!query(0x1a,4U) || (s_rx.Data[2]&3U)){arm_fail(7U);return;}
        s_options=s_rx.Data[2];s_phase=1U;return;
    }
    if(s_phase==1U) {
        if(!position()){arm_fail(7U);return;}s_before=s_current;
        delta=s_goal-s_current;
        if(!(fabsf(delta)<=(s_address==5U?VEHICLE_LIFT_MAX_TARGET_PULSES*360.0f/3200.0f:180.0f))){arm_fail(8U);return;}
        s_did_move=fabsf(delta)>0.2f;
        units=(uint32_t)(fabsf(delta)*((s_options&0x80U)?100.0f:10.0f)+0.5f);
        speed=(uint32_t)((s_address==6U?VEHICLE_EXTENSION_RPM:
                         (delta*VEHICLE_LIFT_DOWN_SIGN<0.0f?VEHICLE_LIFT_ASCENT_RPM:VEHICLE_LIFT_RPM))*10.0f+0.5f);
        memset(s_move,0,15);s_move[0]=0xfd;s_move[1]=delta<0;
        {
            const uint32_t accel=s_address==6U?VEHICLE_EXTENSION_ACCEL_RPM_S:VEHICLE_LIFT_ACCEL_RPM_S;
            s_move[2]=s_move[4]=(uint8_t)(accel>>8);
            s_move[3]=s_move[5]=(uint8_t)accel;
        }
        s_move[6]=(uint8_t)(speed>>8);s_move[7]=(uint8_t)speed;
        s_move[8]=units>>24;s_move[9]=units>>16;s_move[10]=units>>8;s_move[11]=units;
        s_move[12]=2;s_move[14]=0x6b;s_phase=2U;return;
    }
    if(s_phase==2U) {
        if(!query(0x35,5U) || s_rx.Data[2] || s_rx.Data[3]){arm_fail(7U);return;}
        s_phase=3U;return;
    }
    if(s_phase==3U) {
        if(VehicleArm_Exchange(s_address,q,5U,3U,&s_rx)!=1U || s_rx.Data[1]!=2U){arm_fail(7U);return;}
        s_phase=4U;return;
    }
    if(s_phase==4U) {
        if(s_did_move &&
           (VehicleArm_Exchange(s_address,s_move,15U,3U,&s_rx)!=1U || (s_rx.Data[1]!=2U && s_rx.Data[1]!=0x9fU)))
        {arm_fail(7U);return;}s_phase=5U;return;
    }
    if(s_phase==5U) {
        if(!query(0x3a,3U) || !(s_rx.Data[1]&1U) || (s_rx.Data[1]&0x08U)){arm_fail(9U);return;}
        s_flags=s_rx.Data[1];
        if(s_flags&4U){if(s_address==5U){arm_fail(9U);return;}if(!s_stall_active){s_stall_active=1;s_stall_ms=now;}else if(now-s_stall_ms>=SOURCE_EXTENSION_STALL_CONFIRM_MS){arm_fail(9U);return;}}
        else s_stall_active=0U;
        s_phase=6U;return;
    }
    if(s_phase==6U) {
        if(!position()){arm_fail(7U);return;}
        if(s_current<fminf(s_before,s_goal)-2.0f || s_current>fmaxf(s_before,s_goal)+2.0f){arm_fail(8U);return;}
        s_phase=7U;return;
    }
    if(!query(0x35,5U)){arm_fail(7U);return;}
    if(!s_rx.Data[2] && !s_rx.Data[3] && !(s_flags&0x0cU) && (!s_did_move || (s_flags&2U)) && fabsf(s_current-s_goal)<=0.3f)s_samples++;else s_samples=0;
    if(s_samples>=3U) {
        if(s_address==6U)StartupAxes_SetExtensionHoldTarget(s_goal);
        g_vehicle_arm_axis_owned=0U;g_vehicle_arm_state=2U;
    } else s_phase=5U;
#endif
}
