/* Included by vehicle_arm.c: sole CAN task owns all bus calls. No new task,
 * serial start command, key shortcut, power toggle or fabricated feedback. */
#include "source_parallel_flow.h"
extern volatile uint32_t g_stage3_placed_count,g_stage3_recovered_count;
#include "source_pick_extension_lead_20261115.h"
#include "chassis_auto_test.h"
#include "app_zone2.h"
volatile uint32_t g_source_parallel_state,g_source_parallel_cause,g_source_parallel_started_mask;
volatile uint32_t g_source_parallel_done_mask,g_source_parallel_stop_mask,g_source_parallel_start_skew_ms;
volatile SPF_PollFirst g_source_parallel_poll_first;
typedef char SPF_PollFirstSizeCheck[sizeof(SPF_PollFirst)==100U?1:-1];
#if !APP_MOTOR_OFFLINE_ONLY
extern volatile uint32_t g_dm_parallel_group_active,g_dm_parallel_group_go,g_dm_stage2_sync;
extern volatile uint32_t g_dm_initial_observe;
extern volatile uint32_t g_extension_home_reference_valid;
extern volatile float g_extension_home_reference_deg;
typedef struct {uint32_t phase,options,samples,flags,cycle,stall_active,stall_ms,position_tick,position_cycle,overshoot_active,overshoot_ms;int64_t position_raw;float before,goal,current;uint8_t move[15];} VSP_Axis;
static VSP_Axis vsp_axis[2];
static VSP_Axis vsp_watch_axis[2];
static SPF_Group vsp_watch_group[2];
static float vsp_watch_corridor[2];
static uint32_t vsp_watch_mask,vsp_watch_stop_mask,vsp_watch_cursor,vsp_watch_station_descent_z;
volatile uint32_t g_vsp_watch_samples,g_vsp_watch_fault,g_vsp_watch_fault_sequence;
static float VSP_AxisCorridor(const VSP_Axis *a);
static uint32_t VSP_Stop(void *context,uint32_t bit);
#define VSP_PICK_Z_CONFIRM_MS 150U
enum {VSP_PICK_Z_WAIT=1,VSP_PICK_Z_RECOVERED,VSP_PICK_Z_FAILED,VSP_PICK_Z_TRANSFER};
volatile struct {
 uint32_t sequence,first_ms,stop_ack_ms,end_ms,state;
 float first_error_deg,last_error_deg;
} g_source_pick_z_confirm;

static uint32_t VSP_PickZAcceptHeight(const SPF_Group *g)
{
 return g->command.kind==SPF_CMD_PICK &&
  g->command.lift_limit_pulses==SPF_SOURCE_TASK_MAX_LIFT_PULSES &&
  (g->command.goal.lift_pulses==(float)SOURCE_PICK_PULSES ||
   g->command.goal.lift_pulses==(float)SPF_SOURCE_TASK_MAX_LIFT_PULSES);
}
static uint32_t VSP_PickZHeightConfirmed(const SPF_Group *g)
{
 return VSP_PickZAcceptHeight(g) && g_source_pick_z_confirm.sequence==g->command.sequence &&
  g_source_pick_z_confirm.state==VSP_PICK_Z_RECOVERED;
}
static uint32_t VSP_PickZReachedHeight(const VSP_Axis *a)
{
 const float error=(a->current-a->goal)*VEHICLE_LIFT_DOWN_SIGN;
 return error>= -SOURCE_TOP_TOLERANCE_DEG && error<=SOURCE_PICK_LIFT_OVERSHOOT_DEG;
}
static uint32_t VSP_ZDescending(const VSP_Axis *a)
{
 return (a->goal-a->before)*VEHICLE_LIFT_DOWN_SIGN>0.0f;
}
static uint32_t VSP_StationHeightReached(const VSP_Axis *a)
{
 return (a->current-a->goal)*VEHICLE_LIFT_DOWN_SIGN>=-22.5f;
}
uint32_t VehicleArm_PositionChainActive(void)
{return Low_Busy() || Stage3_PositionChainActive();}

static SPF_Group vsp_group,vsp_carry_place;
static uint32_t vsp_carry_leg,vsp_carry_sent,vsp_lift_start_cycle;
static uint32_t vsp_carry_origin_sampled;
volatile uint32_t g_vsp_carry_first_stage,g_vsp_carry_first_node,g_vsp_carry_first_command;
volatile uint32_t g_vsp_carry_first_exchange,g_vsp_carry_first_flags,g_vsp_carry_first_speed_raw;
volatile uint32_t g_vsp_carry_first_broadcast_result,g_vsp_carry_first_sequence;
volatile uint32_t g_vsp_carry_wait_speed_count,g_vsp_carry_wait_speed_node,g_vsp_carry_wait_speed_raw;
enum {VSP_CARRY_DIAG_CACHE=1,VSP_CARRY_DIAG_FLAGS,VSP_CARRY_DIAG_SPEED,
      VSP_CARRY_DIAG_ORIGIN,VSP_CARRY_DIAG_BROADCAST,VSP_CARRY_DIAG_TIMEOUT};
static void VSP_CarryFirst(uint32_t stage,uint32_t node,uint32_t cmd,uint32_t exchange,
                           uint32_t flags,uint32_t speed,uint32_t broadcast)
{
 if(g_vsp_carry_first_stage)return;
 g_vsp_carry_first_node=node;g_vsp_carry_first_command=cmd;
 g_vsp_carry_first_exchange=exchange;g_vsp_carry_first_flags=flags;
 g_vsp_carry_first_speed_raw=speed;g_vsp_carry_first_broadcast_result=broadcast;
 g_vsp_carry_first_sequence=vsp_group.command.sequence;g_vsp_carry_first_stage=stage;
}
extern volatile uint32_t g_dm_stage3_carry_target_feedback;
static SPF_Group *VSP_StepperGroup(void)
{return vsp_carry_leg?&vsp_carry_place:&vsp_group;}
/* Commanded trapezoid duration, measured from the synchronized start frame. */
static uint32_t VSP_AxisMotionMs(const VSP_Axis *axis)
{
 const float rpm=(float)(((uint32_t)axis->move[6]<<8)|axis->move[7])*0.1f;
 const float accel=(float)(((uint32_t)axis->move[2]<<8)|axis->move[3]);
 const float degrees=fabsf(axis->goal-axis->before);
 if(degrees<=0.0f || rpm<=0.0f || accel<=0.0f)return 0U;
 const float ramp_time=rpm/accel;
 const float cruise_equivalent=degrees/(6.0f*rpm);
 const float seconds=cruise_equivalent<=ramp_time?
  2.0f*sqrtf(degrees/(6.0f*accel)):cruise_equivalent+ramp_time;
 return (uint32_t)ceilf(seconds*1000.0f);
}

volatile uint32_t g_source_parallel_sync_tick;
static uint32_t vsp_x_start_ms,vsp_z_start_ms,vsp_yaw_start_ms,vsp_yaw_motion_ms;

static uint32_t VSP_TimedMotion(const SPF_Group *g)
{
 return (Low_Busy() && g->command.lift_limit_pulses==SPF_SOURCE_TASK_MAX_LIFT_PULSES) ||
  S3_StationWorkOwned();
}

static uint32_t VSP_MotionDue(uint32_t bit,uint32_t now)
{
 const SPF_Group *g=bit==SPF_DM?&vsp_group:VSP_StepperGroup();
 if(!(g->started&bit) || (g==&vsp_carry_place && !vsp_carry_sent))return 0U;
 if(bit==SPF_DM)return now-vsp_yaw_start_ms>=vsp_yaw_motion_ms;
 const VSP_Axis *axis=&vsp_axis[bit==SPF_EXT?0:1];
 const uint32_t start=axis->move[13]?g_source_parallel_sync_tick:
  (bit==SPF_EXT?vsp_x_start_ms:vsp_z_start_ms);
 return now-start>=VSP_AxisMotionMs(axis);
}

static uint32_t vsp_fast_lift;
/* Only the mission pickup-to-carrier transition stages absolute targets. */
static uint32_t vsp_return_pending;
volatile uint32_t g_low_return_cache_ms,g_low_return_sync_ms;
static uint32_t vsp_pick_x_origin_cycle;
static uint32_t vsp_pick_lead_ms;
static uint32_t vsp_pick_sync,vsp_pick_queued,vsp_observe_handoff;
static uint32_t vsp_loaded_sync_sent,vsp_loaded_z_cycle,vsp_loaded_dm_stop;
extern volatile uint32_t g_dm_stage3_empty_target_sent;
volatile uint32_t g_arm_command_tick,g_arm_extension_speed_raw,g_arm_extension_accel_raw;
volatile uint32_t g_arm_lift_speed_raw,g_arm_lift_direction,g_arm_lift_accel_raw;

/* Last sampled business lift speed by commanded direction, in 0.1 RPM. */
volatile uint32_t g_lift_move_speed_raw[2],g_lift_move_peak_speed_raw[2],g_lift_move_speed_tick[2];
volatile uint32_t g_vsp_prepare_miss,g_vsp_prepare_nonzero,g_vsp_prepare_speed_raw,g_vsp_prepare_wait_address;
static uint32_t vsp_dm_posted,vsp_dm_cycle,vsp_owned,vsp_dm_hold_tick,vsp_storage_exit_sequence;
static uint32_t VSP_Query(uint8_t address,uint8_t command,uint8_t count)
{uint8_t q[2];q[0]=command;q[1]=0x6b;return VehicleArm_Exchange(address,q,2,count,&s_rx)==1;}
#define VSP_LEGACY_X_SCALE 0x100U
static float VSP_PositionScale(const VSP_Axis *a)
{return (a->options&(0x80U|VSP_LEGACY_X_SCALE))==0x80U?100.0f:10.0f;}
static uint32_t VSP_Position(uint8_t address,VSP_Axis *a)
{
 uint32_t raw;if(!VSP_Query(address,0x36,7) || s_rx.Data[1]>1)return 0;
 raw=((uint32_t)s_rx.Data[2]<<24)|((uint32_t)s_rx.Data[3]<<16)|((uint32_t)s_rx.Data[4]<<8)|s_rx.Data[5];
 /* 2026-11-08 (ZDT X42S manual 5.3.10/5.5.13): the X-firmware 0xFD 15-byte frame is
  * the trapezoid position mode and its position field is 0.1 deg, not pulses:
  * 3200 units = 320.0 deg. The 0x36 readback uses the same 0.1 deg scale, so the
  * old *360/3200 inflated every position by 1.125x. */
 a->current=(s_rx.Data[1]?-1.0f:1.0f)*(float)raw/
  VSP_PositionScale(a);
 a->position_raw=s_rx.Data[1]?-(int64_t)raw:(int64_t)raw;
 a->position_tick=(uint32_t)xTaskGetTickCount();a->position_cycle++;
 if(address==5){g_vehicle_lift_current_deg=a->current;g_vehicle_lift_feedback_valid=1;}
 else {g_startup_extension_current_deg=a->current;g_startup_extension_feedback_valid=1;}
 return 1;
}
extern uint32_t Stage3_FastTransferStopPending(void);
uint32_t VehicleArm_Stage3EmptyHandoffActive(void)
{return vsp_owned && vsp_group.command.kind==SPF_CMD_STAGE3_EMPTY_HANDOFF;}
uint32_t VehicleArm_Stage3CarryActive(void)
{return vsp_owned && vsp_group.command.kind==SPF_CMD_STAGE3_CARRY_RISE;}
uint32_t VehicleArm_Stage3EmptyTargetPosted(float goal)
{return (VehicleArm_Stage3EmptyHandoffActive() || VehicleArm_Stage3CarryActive()) &&
 vsp_dm_posted && goal==vsp_group.command.goal.dm_deg;}
uint32_t VehicleArm_Stage3GroupStopPending(void)
{
 return vsp_owned && (vsp_group.command.kind==SPF_CMD_STAGE3_LOADED_RETURN ||
                      vsp_group.command.kind==SPF_CMD_STAGE3_EMPTY_HANDOFF ||
                      vsp_group.command.kind==SPF_CMD_STAGE3_CARRY_RISE ||
                      vsp_group.command.kind==SPF_CMD_STAGE3_STORAGE_EXIT) &&
  (vsp_group.state==4U || !SingleTeach_ReferencesReady() || Stage3_FastTransferStopPending());
}
static uint32_t VSP_Stage3SyncStopPending(void)
{
 return (vsp_group.command.kind==SPF_CMD_STAGE3_FAST_TRANSFER && Stage3_FastTransferStopPending()) ||
  VehicleArm_Stage3GroupStopPending();
}
static uint32_t VSP_LoadedReturnHeightReady(uint32_t now)
{
 const VSP_Axis *z=&vsp_axis[1];
 uint32_t scale=g_lift_ruler_controller.top_scale;
 int64_t depth;
 /* Competition loaded return: use the actual stroke to the safe slot height. */
 if(vsp_group.command.kind==SPF_CMD_STAGE3_LOADED_RETURN && vsp_group.command.carrier_yaw_arrival){
  const float stroke=(z->before-z->goal)*VEHICLE_LIFT_DOWN_SIGN;
  const float remaining=(z->current-z->goal)*VEHICLE_LIFT_DOWN_SIGN;
  return vsp_loaded_sync_sent && z->position_cycle!=vsp_loaded_z_cycle &&
   (uint32_t)(now-z->position_tick)<=150U && (scale==10U || scale==100U) &&
   stroke>0.0f && remaining>=-SOURCE_TOP_TOLERANCE_DEG && 3.0f*remaining<=stroke;
 }
 if(VSP_TimedMotion(&vsp_group))return VSP_MotionDue(SPF_LIFT,now);
 /* 广播发送前的准备位置不算；用原始反馈比较机械顶部到当前位置。 */
 if(!vsp_loaded_sync_sent || z->position_cycle==vsp_loaded_z_cycle ||
    (uint32_t)(now-z->position_tick)>150U || (scale!=10U && scale!=100U))return 0U;
 if(vsp_group.command.kind==SPF_CMD_STAGE3_LOADED_RETURN)
  return (z->before-z->current)*VEHICLE_LIFT_DOWN_SIGN*(3200.0f/360.0f)>=
         VEHICLE_RING_RECOVERY_YAW_RISE_MM*SOURCE_LIFT_PULSES_PER_MM;
 depth=(z->position_raw-g_lift_ruler_controller.top_position_raw)*3200;
 if(VEHICLE_LIFT_DOWN_SIGN<0.0f)depth=-depth;
 return depth>=0 && depth<=(int64_t)2000U*360U*scale;
}
static uint32_t VSP_StorageExitHeightReady(uint32_t now)
{
 const VSP_Axis *z=&vsp_axis[1];
 uint32_t scale=g_lift_ruler_controller.top_scale;
 if(!vsp_owned || vsp_group.command.kind!=SPF_CMD_STAGE3_STORAGE_EXIT ||
    vsp_group.state==4U || !vsp_storage_exit_sequence ||
    vsp_group.command.sequence!=vsp_storage_exit_sequence ||
    !(vsp_group.started&SPF_LIFT) || z->position_cycle==vsp_lift_start_cycle ||
    (uint32_t)(now-z->position_tick)>150U || (scale!=10U && scale!=100U))return 0U;
 if(vsp_group.command.storage_return){
  /* Flat storage: latch the actual start at prepare, not the nominal ring depth. */
  const float top=SingleTeach_TopDeg();
  const float initial=(z->before-top)*VEHICLE_LIFT_DOWN_SIGN;
  const float remaining=(z->current-top)*VEHICLE_LIFT_DOWN_SIGN;
  const float divisor=vsp_group.command.item==2U?2.0f:3.0f;
  return initial>0.0f && remaining>=-SOURCE_TOP_TOLERANCE_DEG && divisor*remaining<=initial;
 }
 /* Stack: actual upward travel from the start of this return, independent of X. */
 return (z->before-z->current)*VEHICLE_LIFT_DOWN_SIGN>=
        40.0f*SOURCE_LIFT_PULSES_PER_MM*360.0f/3200.0f;
}
static uint32_t S3_TouchdownAllowed(void);
static uint32_t VSP_TouchdownDelta(float delta,float down_sign,uint32_t scale)
{
 float down=delta*down_sign;
 float max_deg=(float)SPF_STAGE3_TOUCHDOWN_MAX_PULSES*360.0f/3200.0f;
 /* The two driver scales are fixed by node-5 status. Reject rounding to zero. */
 return (scale==10U || scale==100U) && down>0.0f && down<=max_deg &&
  down*(float)scale>=0.5f;
}
/* Only the validated automatic pickup-to-carrier transfer. The next
 * position and status are still read live before the owner starts it. */
static uint32_t VSP_SourceReturnProfile(const SPF_Command *c)
{
 return c->kind==SPF_CMD_TRANSFER &&
  c->lift_limit_pulses==SPF_SOURCE_TASK_MAX_LIFT_PULSES && c->carrier_yaw_arrival &&
  c->goal.lift_pulses==(float)SOURCE_RETURN_PULSES && c->goal.extension_mm==0.0f;
}
static uint32_t VSP_SourceReturn(const SPF_Command *c)
{
 return c==&vsp_group.command && Low_Busy() && VSP_SourceReturnProfile(c);
}
static uint32_t VSP_Prepare(void *context,uint32_t bit,const SPF_Command *c)
{
 VSP_Axis *a;uint8_t address,enable[5]={0xf3,0xab,1,0,0x6b};uint32_t units,speed,absolute;float delta;
 (void)context;
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
 if(Low_CompetitionPickActive()){
  uint32_t side=SC_SidePreparePickup();
  if(side!=1U)return side;
 }
#endif
 if(bit==SPF_DM){
  const uint32_t source_yaw_handoff=vsp_observe_handoff || Low_LegacyDeparture();
  if(VehicleArm_Stage3GroupStopPending())return 2U;
  if(vsp_observe_handoff &&
     ((uint32_t)xTaskGetTickCount()-vsp_group.begin_ms>=3000U ||
      g_dm_jog_first_fault || (g_dm_jog_state==8U && g_dm_jog_result!=2U)))return 2U;
  if(!vsp_dm_posted){
   /* Let the carrier reach hold before posting an observation or departure goal. */
   if(source_yaw_handoff && (DM_CAN2_JogIsBusy() || g_dm_jog_request))return 0U;
   if((c->kind==SPF_CMD_STAGE3_LOADED_RETURN || c->kind==SPF_CMD_STAGE3_CARRY_RISE) &&
      !VSP_LoadedReturnHeightReady((uint32_t)xTaskGetTickCount()))return 0U;
   if(c->kind==SPF_CMD_STAGE3_STORAGE_EXIT &&
      !VSP_StorageExitHeightReady((uint32_t)xTaskGetTickCount()))return 0U;
   if(!g_dm_can2_feedback_valid || (uint32_t)xTaskGetTickCount()-g_dm_can2_feedback_tick>=100)return 0;
   g_dm_carrier_yaw_arrival=c->carrier_yaw_arrival;
   g_dm_parallel_group_active=1;g_dm_parallel_group_go=0;
   g_dm_source_smooth=0;g_dm_point_enable=1;g_dm_posvel_speed_deg_s=c->dm_deg_s;
   g_dm_pick_target_deg=g_dm_place_target_deg=c->goal.dm_deg;
   vsp_yaw_motion_ms=(uint32_t)ceilf(1000.0f*
    fabsf(c->goal.dm_deg-g_dm_can2_logical_position_deg)/c->dm_deg_s);
   g_dm_jog_request=c->goal.dm_deg>=g_dm_can2_logical_position_deg?4:5;
   vsp_dm_cycle=g_dm_can2_read_cycle;vsp_dm_hold_tick=g_dm_can2_feedback_tick;vsp_dm_posted=1;return 0;
  }
  if(g_dm_jog_first_fault || (g_dm_jog_state==8 && g_dm_jog_result!=2))return 2;
  /* 常使能直改目标：请求已被CAN任务消费并进入运动态即放行，不再等使能步骤。 */
  if(g_dm_jog_request)return 0;
  /* A moving or enabled state can still belong to the previous point. */
  if(source_yaw_handoff && (g_dm_point_latched_deg!=c->goal.dm_deg ||
     !g_dm_can2_feedback_valid || g_dm_can2_motor_state!=1U ||
     (uint32_t)xTaskGetTickCount()-g_dm_can2_feedback_tick>=100U))return 0U;
  if(g_dm_jog_state==4U || g_dm_jog_state==5U)return 1;
  if(g_dm_jog_state==7U && g_dm_posvel_holding && g_dm_jog_result==1U &&
     fabsf(g_dm_can2_logical_position_deg-c->goal.dm_deg)<=3.0f)return 1;
  if(g_dm_stage2_sync && g_dm_jog_state==3U && g_dm_can2_motor_state==1U &&
     g_dm_can2_feedback_tick!=vsp_dm_hold_tick && (uint32_t)xTaskGetTickCount()-g_dm_can2_feedback_tick<100U)return 1U;
  return g_dm_jog_state==3 && g_dm_can2_motor_state==1 &&
   g_dm_can2_read_cycle!=vsp_dm_cycle && (uint32_t)xTaskGetTickCount()-g_dm_can2_feedback_tick<100;
 }
 address=bit==SPF_EXT?6:5;a=&vsp_axis[bit==SPF_EXT?0:1];
 absolute=vsp_return_pending || VSP_SourceReturn(c) || (address==6U && VehicleArm_PositionChainActive());
 switch(a->phase){
 case 0:
  if(!VSP_Query(address,0x1a,4))return 0;
  if(s_rx.Data[2]&3)return 2;
  a->options=s_rx.Data[2];
  /* Latch the legacy X scale with the command so its later watch uses it too. */
  if(address==6U && !Stage3_Owns())a->options|=VSP_LEGACY_X_SCALE;
  if((vsp_fast_lift || c->kind==SPF_CMD_STAGE3_TOUCHDOWN ||
      c->kind==SPF_CMD_STAGE3_LOADED_RETURN || c->kind==SPF_CMD_STAGE3_EMPTY_HANDOFF ||
      c->kind==SPF_CMD_STAGE3_CARRY_RISE || c->kind==SPF_CMD_STAGE3_CARRY_PLACE ||
      c->kind==SPF_CMD_STAGE3_STORAGE_EXIT) && address==5U &&
   ((a->options&0x80U)?100U:10U)!=g_lift_ruler_controller.top_scale)return 2;
  a->phase=1;return 0;
 case 1:
  if(vsp_return_pending){
   /* Use the commanded stroke for the motion envelope and duration only.
    * The absolute destination does not depend on a fresh position sample. */
   a->before=a->goal;
  }else{
   if(!VSP_Position(address,a))return 0;
   a->before=a->current;
  }
  if(c->kind==SPF_CMD_STAGE3_CARRY_PLACE && !VSP_TimedMotion(&vsp_group) &&
    (address==6U?fabsf(a->current-g_extension_home_reference_deg)>SOURCE_EXTENSION_ZERO_DONE_DEG:
     fabsf(a->current-(float)g_lift_ruler_controller.safe_position_raw/
          (float)g_lift_ruler_controller.top_scale)>SOURCE_TOP_TOLERANCE_DEG))return 2U;
  a->goal=address==6?g_extension_home_reference_deg+STARTUP_EXTENSION_EXTEND_SIGN*c->goal.extension_mm*VEHICLE_EXTENSION_PULSES_PER_MM*360.0f/3200.0f:
   SingleTeach_TopDeg()+VEHICLE_LIFT_DOWN_SIGN*c->goal.lift_pulses*360.0f/3200.0f;
  delta=a->goal-a->before;
  if(c->kind==SPF_CMD_STAGE3_TOUCHDOWN &&
     !VSP_TouchdownDelta(delta,VEHICLE_LIFT_DOWN_SIGN,(a->options&0x80U)?100U:10U))return 2;
  /* 2026-11-08: the old 612.1 deg cap was 170mm at the wrong 32 pulses/mm scale.
   * With the measured 294.4 pulses/mm a full 170mm stroke is ~5630 deg, so derive the
   * cap from the same constants instead of a hard-coded angle. */
  /* Loaded source return targets the referenced carrier height from live Z.
   * The pickup depth limits the target, not the upward travel after pickup. */
  if(!(address==5U && Low_Busy() && c==&vsp_group.command && c->kind==SPF_CMD_TRANSFER &&
       c->lift_limit_pulses==SPF_SOURCE_TASK_MAX_LIFT_PULSES && c->carrier_yaw_arrival &&
       c->goal.lift_pulses==(float)SOURCE_RETURN_PULSES && delta*VEHICLE_LIFT_DOWN_SIGN<=0.0f) &&
     !(fabsf(delta)<=(address==6?(170.0f*VEHICLE_EXTENSION_PULSES_PER_MM*360.0f/3200.0f+0.1f):((float)(c->lift_limit_pulses?c->lift_limit_pulses:SPF_MAX_LIFT_PULSES)*360.0f/3200.0f+0.1f))))return 2;
  /* 2026-11-08 (ZDT X42S manual 5.3.10): X-firmware trapezoid position mode takes the
   * position field in 0.1 deg, so 360.0 deg -> 3600. The previous deg*3200/360 sent
   * only 3200 for the same 360 deg target, i.e. 320.0 deg, an 11.1% shortfall. */
  units=(uint32_t)(fabsf(absolute?a->goal:delta)*VSP_PositionScale(a)+0.5f);
  speed=(uint32_t)((address==6?c->extension_rpm:c->lift_rpm)*10.0f+.5f);

  memset(a->move,0,15);a->move[0]=0xfd;a->move[1]=(absolute?a->goal:delta)<0;
  a->move[2]=(uint8_t)(c->stepper_accel_rpm_s>>8);
  a->move[3]=(uint8_t)c->stepper_accel_rpm_s;
  a->move[4]=(uint8_t)(c->stepper_accel_rpm_s>>8);a->move[5]=(uint8_t)c->stepper_accel_rpm_s;
  if(address==6U){
   const uint32_t observe=c->kind==SPF_CMD_SOURCE_OBSERVE_PREP ||
    (c->kind==SPF_CMD_TRANSFER && !c->lift_limit_pulses && Low_Busy() && c->goal.extension_mm==65.0f);
   const uint32_t rough_first=c->lift_limit_pulses==SPF_STAGE3_MAX_LIFT_PULSES &&
    g_stage3_state==5U && g_stage3_cycle_mode==1U && g_stage3_item==0U &&
    g_stage3_placed_count==3U && !g_stage3_recovered_count &&
    g_stage3_phase>=17U && g_stage3_phase<=19U;
   const uint32_t source_pick=c==&vsp_group.command && c->kind==SPF_CMD_PICK && Low_CompetitionPickActive();
   const uint32_t accel=observe?VEHICLE_SOURCE_OBSERVE_EXTENSION_ACCEL:
    (rough_first?VEHICLE_ROUGH_RECOVERY_EXTENSION_ACCEL:
     (source_pick?800U:(c->lift_limit_pulses?600U:VEHICLE_EXTENSION_ACCEL_RPM_S)));
   const float rpm=observe?VEHICLE_SOURCE_OBSERVE_EXTENSION_RPM:
    (rough_first?VEHICLE_ROUGH_RECOVERY_EXTENSION_RPM:
     (c->lift_limit_pulses?VEHICLE_STATION_EXTENSION_RPM:VEHICLE_EXTENSION_RPM));
   speed=(uint32_t)(rpm*10.0f+.5f);
   a->move[2]=a->move[4]=(uint8_t)(accel>>8);
   a->move[3]=a->move[5]=(uint8_t)accel;
  }
  if(address==5U){
   const uint32_t source_return=Low_Busy() && c->kind==SPF_CMD_TRANSFER &&
      c->carrier_yaw_arrival && c->lift_limit_pulses==SPF_SOURCE_TASK_MAX_LIFT_PULSES;
   const uint32_t storage_ascent=S3_StationWorkOwned() &&
      (g_stage3_cycle_mode==0U || g_stage3_cycle_mode==2U);
   const uint32_t rough_recovery=c->kind==SPF_CMD_STAGE3_LOADED_RETURN && c->carrier_yaw_arrival;
   const float ascent=rough_recovery?VEHICLE_ROUGH_RECOVERY_RPM:source_return?VEHICLE_SOURCE_RETURN_RPM:
      (storage_ascent?VEHICLE_STORAGE_ASCENT_RPM:VEHICLE_LIFT_ASCENT_RPM);
   speed=(uint32_t)((delta*VEHICLE_LIFT_DOWN_SIGN<0.0f?ascent:VEHICLE_LIFT_RPM)*10.0f+.5f);
   a->move[2]=a->move[4]=(uint8_t)(VEHICLE_LIFT_ACCEL_RPM_S>>8);
   a->move[3]=a->move[5]=(uint8_t)VEHICLE_LIFT_ACCEL_RPM_S;
   if(units){
    g_lift_move_speed_raw[a->goal<a->before]=g_lift_move_peak_speed_raw[a->goal<a->before]=0U;
    g_lift_move_speed_tick[a->goal<a->before]=0U;
   }
  }
  g_arm_command_tick=(uint32_t)xTaskGetTickCount();
  if(address==6U){g_arm_extension_speed_raw=speed;g_arm_extension_accel_raw=((uint32_t)a->move[2]<<8)|a->move[3];}
  else {g_arm_lift_speed_raw=speed;g_arm_lift_direction=a->goal<a->before;g_arm_lift_accel_raw=((uint32_t)a->move[2]<<8)|a->move[3];}
  a->move[6]=(uint8_t)(speed>>8);a->move[7]=(uint8_t)speed;
  a->move[8]=(uint8_t)(units>>24);a->move[9]=(uint8_t)(units>>16);a->move[10]=(uint8_t)(units>>8);a->move[11]=(uint8_t)units;
  a->move[12]=absolute?1U:2U;a->move[14]=0x6b;
  if(vsp_return_pending){a->phase=0U;return 1U;}
  /* Both axes are still enabled from this pickup. Never re-enable a
   * disabled drive here. Use the normal status check before starting. */
  a->phase=VSP_SourceReturn(c)?4U:2U;return 0;
 case 2:
  if(absolute){a->phase=3U;return 0U;}
  if(!VSP_Query(address,0x35,5)){
   g_vsp_prepare_miss++;g_vsp_prepare_wait_address=address;a->cycle=1U;return 0;
  }
  if(s_rx.Data[1]>1U)return 2;
  g_vsp_prepare_speed_raw=((uint32_t)s_rx.Data[2]<<8)|s_rx.Data[3];
  if(g_vsp_prepare_speed_raw){
   g_vsp_prepare_nonzero++;g_vsp_prepare_wait_address=address;a->cycle=1U;return 0;
  }
  /* A wait may have changed the relative-move origin. Re-read it once,
   * rebuild the same physical goal, then require zero speed again. */
  if(a->cycle){a->cycle=0U;a->phase=1U;return 0;}
  a->phase=3;return 0;
 case 3:
  if(VehicleArm_Exchange(address,enable,5,3,&s_rx)!=1)return 0;
  if(s_rx.Data[1]!=2)return 2;
  a->phase=4;return 0;
 default:
  if(!VSP_Query(address,0x3a,3))return 0;
  if(!(s_rx.Data[1]&1) || (s_rx.Data[1]&0x08))return 2;
  if(s_rx.Data[1]&4){
   if(address==5)return 2;
   if(!a->stall_active){a->stall_active=1;a->stall_ms=(uint32_t)xTaskGetTickCount();}
   else if((uint32_t)xTaskGetTickCount()-a->stall_ms>=SOURCE_EXTENSION_STALL_CONFIRM_MS)return 2;
  }else a->stall_active=0;
  return 1;
 }
}
static float VSP_AxisCorridor(const VSP_Axis *a)
{
 float corridor=a==&vsp_axis[0]?SOURCE_EXTENSION_CORRIDOR_DEG:SOURCE_LIFT_MOVING_CORRIDOR_DEG;
 if(a==&vsp_axis[0] && g_stage3_state==5U && g_stage3_cycle_mode==1U &&
    g_stage3_item==0U && g_stage3_placed_count==3U && !g_stage3_recovered_count &&
    vsp_group.command.kind==SPF_CMD_STAGE3_FAST_TRANSFER && (vsp_group.command.axes_mask&SPF_EXT))
  corridor=SOURCE_FIRST_RECOVERY_CORRIDOR_MM*VEHICLE_EXTENSION_PULSES_PER_MM*360.0f/3200.0f;
 return corridor;
}
static uint32_t VSP_PositionWindow(const SPF_Group *g,const VSP_Axis *a,uint32_t bit,float corridor)
{
 float lo=fminf(a->before,a->goal)-corridor,hi=fmaxf(a->before,a->goal)+corridor;
 /* The active poll and released-axis watcher both carry this command.
  * Only extend the downward side at the origin of an upward source return. */
 if(bit==SPF_LIFT && VSP_SourceReturnProfile(&g->command) &&
    (a->before-a->goal)*VEHICLE_LIFT_DOWN_SIGN>0.0f){
  const float allowance=SOURCE_RETURN_START_DOWN_MM*SOURCE_LIFT_PULSES_PER_MM*360.0f/3200.0f;
  if(VEHICLE_LIFT_DOWN_SIGN>0.0f)hi=a->before+allowance;
  else lo=a->before-allowance;
 }
 /* Only the deep endpoint of the automatic source pickup gets extra travel. */
 if(bit==SPF_LIFT && VSP_PickZAcceptHeight(g) && VSP_ZDescending(a)){
  if(VEHICLE_LIFT_DOWN_SIGN>0.0f)hi=a->goal+SOURCE_PICK_LIFT_OVERSHOOT_DEG;
  else lo=a->goal-SOURCE_PICK_LIFT_OVERSHOOT_DEG;
 }
 return a->current>=lo && a->current<=hi;
}
/* Both different goals are cached first. One CAN broadcast releases X/Z.
 * Success here means transmitted, never measured physical simultaneity. */
extern uint32_t Stage3_FastTransferStopPending(void);
static uint32_t VSP_QueuedAxes(const SPF_Group *g)
{
 return g->command.axes_mask&(SPF_EXT|SPF_LIFT);
}
static uint32_t VSP_StartQueuedPick(uint32_t bit,VSP_Axis *a,uint8_t address)
{
 uint32_t r;
 SPF_Group *g=VSP_StepperGroup();
 if(VSP_Stage3SyncStopPending())return 0U;
 a->move[13]=1U;
 r=VehicleArm_Exchange(address,a->move,15U,3U,&s_rx);
 if(g->command.kind==SPF_CMD_STAGE3_CARRY_PLACE &&
    ((r!=1U && !(address==6U && r==5U)) ||
     (r==1U && s_rx.Data[1]!=2U && s_rx.Data[1]!=0x9fU)) && !VehicleArm_Stage3GroupStopPending())
  VSP_CarryFirst(VSP_CARRY_DIAG_CACHE,address,0xfdU,r,r==1U?s_rx.Data[1]:0U,0U,0U);
 if(address==6U){
  if(r!=1U && r!=5U)return 0U;
  /* 回收可沿用无应答兼容，但驱动明确拒绝时不得广播。 */
  if(g->command.kind==SPF_CMD_STAGE3_FAST_TRANSFER && g->command.axes_mask==(SPF_DM|SPF_EXT) &&
     (r!=1U || (s_rx.Data[1]!=2U && s_rx.Data[1]!=0x9fU)))return 0U;
  if((g->command.kind==SPF_CMD_STAGE3_LOADED_RETURN || g->command.kind==SPF_CMD_STAGE3_CARRY_PLACE ||
      g->command.kind==SPF_CMD_STAGE3_STORAGE_EXIT ||
      (g->command.kind==SPF_CMD_STAGE3_FAST_TRANSFER && g->delayed_mask==SPF_DM)) && r==1U &&
     s_rx.Data[1]!=2U && s_rx.Data[1]!=0x9fU)return 0U;
 }else if(r!=1U || (s_rx.Data[1]!=2U && s_rx.Data[1]!=0x9fU))return 0U;
 vsp_pick_queued|=bit;
 /* 第二段先缓存；仅在旋转反馈放行时广播。 */
 if(vsp_return_pending || g->command.kind==SPF_CMD_STAGE3_CARRY_PLACE)return 1U;
 if(vsp_pick_queued==VSP_QueuedAxes(g)){
  uint32_t mailbox_submitted;
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
  const uint32_t source_pick=Low_CompetitionPickActive();
#endif
  if(VSP_Stage3SyncStopPending())return 0U;
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
  if(source_pick && !SC_SideReadyForPickup())return 0U;
#endif
  if(CAN1_StartQueuedSourceAxesTracked(&mailbox_submitted)!=1U){
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
   if(source_pick)SC_SideBroadcastFailed(mailbox_submitted);
#endif
   return 0U;
  }
  vsp_watch_mask&=~VSP_QueuedAxes(g);
  g_source_parallel_sync_tick=(uint32_t)xTaskGetTickCount();
#if APP_ZONE2_MISSION_ENABLE && !APP_MOTOR_OFFLINE_ONLY
  if(source_pick)SC_SidePickupReleased(g_source_parallel_sync_tick);
#endif
  if(VSP_QueuedAxes(g)&SPF_LIFT)vsp_lift_start_cycle=vsp_axis[1].position_cycle;
  if(VSP_QueuedAxes(g)&SPF_EXT)vsp_pick_x_origin_cycle=vsp_axis[0].position_cycle;
  if(vsp_group.command.kind==SPF_CMD_STAGE3_LOADED_RETURN){
   vsp_loaded_z_cycle=vsp_axis[1].position_cycle;vsp_loaded_sync_sent=1U;
  }
  if(g_dm_stage2_sync && !(g->delayed_mask&SPF_DM)){g_dm_parallel_group_go=1U;g_dm_initial_observe=0U;}
 }
 return 1U;
}
static uint32_t VSP_Send(void *context,uint32_t bit,const SPF_Command *c)
{
 VSP_Axis *a;uint8_t address;(void)context;(void)c;
 if(bit==SPF_DM){
  if(VSP_Stage3SyncStopPending())return 0U;
  if(!g_dm_stage2_sync || (vsp_group.delayed_mask&SPF_DM))g_dm_parallel_group_go=1;
  return 1;
 }
 address=bit==SPF_EXT?6:5;a=&vsp_axis[bit==SPF_EXT?0:1];a->phase=0;
 if(c->kind==SPF_CMD_STAGE3_CARRY_PLACE)return VSP_StartQueuedPick(bit,a,address);
 if(c->kind==SPF_CMD_STAGE3_EMPTY_HANDOFF){
  uint32_t r;
  if(VehicleArm_Stage3GroupStopPending())return 0U;
  if(bit==SPF_LIFT)vsp_lift_start_cycle=a->position_cycle;
  r=VehicleArm_Exchange(address,a->move,15U,3U,&s_rx);
  if((r==1U && (s_rx.Data[1]==2U || s_rx.Data[1]==0x9fU)) || (address==6U && r==5U)){
   vsp_watch_mask&=~bit;return 1U;
  }
  return 0U;
 }
 if(c->kind==SPF_CMD_STAGE3_CARRY_RISE){
  uint32_t r;
  if(VehicleArm_Stage3GroupStopPending())return 0U;
  /* 升降先直发，旋转真实目标发出后伸缩才直发。零位伸缩仍轮询到位。 */
  if(bit==SPF_EXT && fabsf(a->goal-a->before)<=.2f)return 1U;
  r=VehicleArm_Exchange(address,a->move,15U,3U,&s_rx);
  if(r!=1U || (s_rx.Data[1]!=2U && s_rx.Data[1]!=0x9fU))
   return bit==SPF_EXT && r==5U;
  vsp_watch_mask&=~bit;
  if(bit==SPF_LIFT){
   vsp_lift_start_cycle=a->position_cycle;
   vsp_loaded_sync_sent=1U;vsp_loaded_z_cycle=a->position_cycle;
  }
  return 1U;
 }
 if(c->kind==SPF_CMD_STAGE3_TOUCHDOWN){
  /* The relative frame was prepared from this origin. Read it again before
   * start and do not transmit if it changed or a STOP arrived in the query. */
  if(address!=5U || !S3_TouchdownAllowed() || !VSP_Position(address,a) ||
     a->current!=a->before ||
     !VSP_TouchdownDelta(a->goal-a->current,VEHICLE_LIFT_DOWN_SIGN,(a->options&0x80U)?100U:10U) ||
     !S3_TouchdownAllowed())return 0U;
 }else{
  if(bit==SPF_LIFT)vsp_lift_start_cycle=a->position_cycle;
  if(vsp_pick_sync)return VSP_StartQueuedPick(bit,a,address);
  if(fabsf(a->goal-a->before)<=.2f)return 1;
 }
 {uint8_t n=15U;
  uint32_t r=VehicleArm_Exchange(address,a->move,n,3,&s_rx);
  /* 2026-11-08: for the Emm_V5 11-byte frame the drive does not always answer the
   * ack in the window we allow (r==5 means the frame was sent, ack missed). The
   * 0x36 position loop in VSP_Poll is the real proof of motion, so accept 'sent'
   * here and let the poll decide. Node5 keeps the strict ack check. */
  if((r==1U && (s_rx.Data[1]==2U || s_rx.Data[1]==0x9fU)) || (address==6U && r==5U))vsp_watch_mask&=~bit;
  if(address==6U)return (r==1U || r==5U)?1U:0U;
  return r==1U && (s_rx.Data[1]==2 || s_rx.Data[1]==0x9f);}
}
static uint32_t VSP_Start(void *context,uint32_t bit,const SPF_Command *c)
{
 if(!VSP_Send(context,bit,c))return 0U;
 const uint32_t now=(uint32_t)xTaskGetTickCount();
 if(bit==SPF_DM)vsp_yaw_start_ms=now;
 else if(bit==SPF_EXT)vsp_x_start_ms=now;
 else {
  vsp_z_start_ms=now;
  if(VSP_SourceReturn(c))g_low_return_sync_ms=vsp_pick_sync?g_source_parallel_sync_tick:now;
 }
 return 1U;
}
static uint32_t VSP_TouchdownArrived(float before,float current,const uint8_t *move,uint32_t scale)
{
 uint32_t units=((uint32_t)move[8]<<24)|((uint32_t)move[9]<<16)|((uint32_t)move[10]<<8)|move[11];
 float moved=(current-before)*VEHICLE_LIFT_DOWN_SIGN;
 return units && moved>0.0f && fabsf(moved*(float)scale-(float)units)<=0.5f;
}
static void VSP_PickZConfirmEnd(const VSP_Axis *a,uint32_t state)
{
 if(g_source_pick_z_confirm.state!=VSP_PICK_Z_WAIT)return;
 g_source_pick_z_confirm.last_error_deg=(a->current-a->goal)*VEHICLE_LIFT_DOWN_SIGN;
 g_source_pick_z_confirm.end_ms=(uint32_t)xTaskGetTickCount();
 g_source_pick_z_confirm.state=state;
}

static uint32_t VSP_PollFailure(SPF_Group *g,uint32_t bit,uint32_t node,uint32_t reason,
                                const VSP_Axis *a,uint32_t flags)
{
 uint32_t i;
 volatile SPF_PollFirst *d=&g_source_parallel_poll_first;
 if(node==5U && a->overshoot_active)VSP_PickZConfirmEnd(a,VSP_PICK_Z_FAILED);
 if(!d->valid){
  d->sequence=g->command.sequence;d->run_id=g->command.run_id;d->item=g->command.item;
  d->kind=g->command.kind;d->axis=bit;d->node=node;d->reason=reason;
  d->phase=a?a->phase:g_dm_jog_state;d->flags=flags;d->options=a?(a->options&0xffU):0U;
  d->position_tick=a?a->position_tick:g_dm_can2_feedback_tick;
  d->position_cycle=a?a->position_cycle:g_dm_can2_read_cycle;
  d->started_mask=g->started;d->done_mask=g->done;
  d->dm_state=g_dm_jog_state;d->dm_result=g_dm_jog_result;
  d->dm_first_fault=g_dm_jog_first_fault;d->dm_stop_result=g_dm_jog_stop_result;
  d->now_ms=(uint32_t)xTaskGetTickCount();
  d->before=a?a->before:0.0f;d->current=a?a->current:g_dm_can2_logical_position_deg;
  d->goal=a?a->goal:g->command.goal.dm_deg;
  for(i=0U;i<8U;i++)d->reply[i]=node?s_rx.Data[i]:0U;
  d->valid=1U;
 }
 return 2U;
}
static uint32_t VSP_PickZConfirmBegin(SPF_Group *g,VSP_Axis *a,float previous,uint32_t previous_tick,
                                     uint32_t previous_cycle)
{
 const float error=(a->current-a->goal)*VEHICLE_LIFT_DOWN_SIGN;
 if(g!=&vsp_group || a!=&vsp_axis[1] || g->state!=2U ||
    g->command.kind!=SPF_CMD_PICK || !(g->started&SPF_LIFT) || !Low_CompetitionPickActive() ||
    (a->goal-a->before)*VEHICLE_LIFT_DOWN_SIGN<=0.0f ||
    !(error>SOURCE_LIFT_MOVING_CORRIDOR_DEG) ||
    (VSP_PickZAcceptHeight(g) && error>SOURCE_PICK_LIFT_OVERSHOOT_DEG) || !previous_cycle ||
    a->position_tick-previous_tick>VSP_PICK_Z_CONFIRM_MS ||
    (VSP_PickZAcceptHeight(g)?
     (a->position_tick==previous_tick ||
      (previous-a->before)*VEHICLE_LIFT_DOWN_SIGN< -SOURCE_LIFT_MOVING_CORRIDOR_DEG ||
      (previous-a->goal)*VEHICLE_LIFT_DOWN_SIGN>SOURCE_LIFT_MOVING_CORRIDOR_DEG):
     (!(g->done&SPF_LIFT) && !(fabsf(previous-a->goal)<=SOURCE_LIFT_MOVING_CORRIDOR_DEG))))
  return VSP_PollFailure(g,SPF_LIFT,5U,SPF_POLL_POSITION_WINDOW,a,a->flags);
 a->overshoot_active=1U;a->overshoot_ms=a->position_tick;
 g_source_pick_z_confirm.state=0U;
 g_source_pick_z_confirm.sequence=g->command.sequence;
 g_source_pick_z_confirm.first_ms=a->position_tick;
 g_source_pick_z_confirm.stop_ack_ms=g_source_pick_z_confirm.end_ms=0U;
 g_source_pick_z_confirm.first_error_deg=g_source_pick_z_confirm.last_error_deg=error;
 g_source_pick_z_confirm.state=VSP_PICK_Z_WAIT;
 /* Freeze completion before issuing STOP. The same owner may immediately
  * poll this newly incomplete axis again through SPF_GroupService. */
 g->done&=~SPF_LIFT;
 a->samples=a->phase=0U;
 if(!VSP_Stop(NULL,SPF_LIFT))
  return VSP_PollFailure(g,SPF_LIFT,5U,SPF_POLL_POSITION_WINDOW,a,a->flags);
 g_source_pick_z_confirm.stop_ack_ms=(uint32_t)xTaskGetTickCount();
 return 0U;
}

/* One RAM record per downward station move, from existing CAN samples. */
#define VSP_Z_TRACE_COUNT 128U
typedef struct {
 uint32_t sequence,kind,area,stage_mode,stage_phase,item,color,first_ms,last_ms,samples;
 float before_deg,goal_deg,last_deg,deepest_deg;
} VSP_ZTrace;
volatile VSP_ZTrace g_station_z_trace[VSP_Z_TRACE_COUNT];
volatile uint32_t g_station_z_trace_total;
extern volatile uint32_t g_low_color,g_low_slot,g_stage3_phase,g_stage3_item;

static void VSP_RecordStationZ(const SPF_Group *g,const VSP_Axis *z)
{
 uint32_t total=g_station_z_trace_total;
 volatile VSP_ZTrace *row;
 if((z->goal-z->before)*VEHICLE_LIFT_DOWN_SIGN<=0.0f ||
    !(g->started&SPF_LIFT) || !VehicleArm_PositionChainActive())return;
 row=&g_station_z_trace[(total-1U)&(VSP_Z_TRACE_COUNT-1U)];
 if(!total || row->sequence!=g->command.sequence || row->kind!=g->command.kind){
  row=&g_station_z_trace[total&(VSP_Z_TRACE_COUNT-1U)];
  row->sequence=g->command.sequence;row->kind=g->command.kind;
  row->area=g_region_dispatch_area;row->stage_mode=g_stage3_cycle_mode;
  row->stage_phase=row->area==3U?g_stage3_phase:0U;
  row->item=row->area==1U?g_low_slot:g_stage3_item+1U;
  row->color=row->area==1U?g_low_color:0U;
  row->first_ms=z->position_tick;row->samples=0U;
  row->before_deg=z->before;row->goal_deg=z->goal;row->deepest_deg=z->current;
  g_station_z_trace_total=total+1U;
 }
 row->last_ms=z->position_tick;row->last_deg=z->current;
 if((z->current-row->deepest_deg)*VEHICLE_LIFT_DOWN_SIGN>0.0f)row->deepest_deg=z->current;
 row->samples++;
}

static uint32_t VSP_SourceCenterPick(const SPF_Group *g)
{return g==&vsp_group && g->command.axes_mask==(SPF_EXT|SPF_LIFT) && Low_CompetitionPickActive();}

volatile uint32_t g_rough_z_pick_estimate_ms,g_rough_z_pick_arrival_ms;
volatile uint32_t g_rough_z_place_estimate_ms,g_rough_z_place_arrival_ms;
static uint32_t VSP_RoughZFeedback(const SPF_Group *g)
{
 return S3_StationWorkOwned() && VSP_ZDescending(&vsp_axis[1]) &&
  ((g_stage3_cycle_mode==1U && g_stage3_phase==19U && g==&vsp_group) ||
   g->command.kind==SPF_CMD_STAGE3_CARRY_PLACE ||
   (g->command.kind==SPF_CMD_STAGE3_FAST_TRANSFER && g_stage3_phase==S3_SYNC_PLACE_PHASE) ||
   (g->command.kind==SPF_CMD_TRANSFER && g==&vsp_group && S3_StationTrayPickupOwned()));
}

static uint32_t VSP_PollFeedback(void *context,uint32_t bit)
{
 VSP_Axis *a;uint8_t address;uint32_t zero_return,confirmed_z,station_descent_z,rough_feedback;(void)context;
 SPF_Group *g=bit==SPF_DM?&vsp_group:VSP_StepperGroup();
 if(g==&vsp_carry_place && !vsp_carry_sent)return 0U;
 if(bit==SPF_DM){
  if(g_dm_jog_first_fault)return VSP_PollFailure(g,bit,0U,SPF_POLL_DM_FIRSTFAULT,0,0U);
  if(g_dm_jog_state==8)return VSP_PollFailure(g,bit,0U,SPF_POLL_DM_STATE8,0,0U);
  return ((VehicleArm_PositionChainActive() && !Low_LegacyDeparture() && g_dm_can2_motor_state==1U) ||
    (g_dm_jog_state==7 && g_dm_jog_result==1 && g_dm_posvel_holding)) &&
   (uint32_t)xTaskGetTickCount()-g_dm_can2_feedback_tick<100 && fabsf(g_dm_can2_logical_position_deg-vsp_group.command.goal.dm_deg)<=
   (g->command.carrier_yaw_arrival?VEHICLE_CARRIER_YAW_DONE_DEG:3.0f);
 }
 address=bit==SPF_EXT?6:5;a=&vsp_axis[bit==SPF_EXT?0:1];
 zero_return=(address==6U && g->command.goal.extension_mm==0.0f);
 confirmed_z=address==5U && VSP_PickZHeightConfirmed(g);
 station_descent_z=address==5U && S3_StationWorkOwned() && VSP_ZDescending(a);
 rough_feedback=address==5U && VSP_RoughZFeedback(g);
 if(a->overshoot_active && !VSP_PickZAcceptHeight(g) &&
    (uint32_t)xTaskGetTickCount()-a->overshoot_ms>=VSP_PICK_Z_CONFIRM_MS)
  return VSP_PollFailure(g,bit,address,SPF_POLL_POSITION_WINDOW,a,a->flags);
 if(a->phase==0){
  /* 2026-11-08: one missed poll while the axis is accelerating must not abort the
   * transfer (old code returned 2 -> fault 7 within ~3 s). Retry instead. */
  if(!VSP_Query(address,0x3a,3)){
   a->samples=0;
   return (a->overshoot_active || confirmed_z)?VSP_PollFailure(g,bit,address,SPF_POLL_POSITION_WINDOW,a,a->flags):0U;
  }
  if(!(s_rx.Data[1]&1))return VSP_PollFailure(g,bit,address,SPF_POLL_AXIS_DISABLED,a,s_rx.Data[1]);
  if(s_rx.Data[1]&0x08)return VSP_PollFailure(g,bit,address,SPF_POLL_AXIS_PROTECT,a,s_rx.Data[1]);
  if(s_rx.Data[1]&4){
   if(address==5)return VSP_PollFailure(g,bit,address,SPF_POLL_Z_STALL,a,s_rx.Data[1]);
   if(!a->stall_active){a->stall_active=1;a->stall_ms=(uint32_t)xTaskGetTickCount();}
   else if((uint32_t)xTaskGetTickCount()-a->stall_ms>=SOURCE_EXTENSION_STALL_CONFIRM_MS)
    return VSP_PollFailure(g,bit,address,SPF_POLL_EXT_STALL_TIMEOUT,a,s_rx.Data[1]);
  }else a->stall_active=0;
  a->flags=s_rx.Data[1];a->phase=1;return 0;
 }
 if(a->phase==1){
  float previous=a->current;
  uint32_t previous_tick=a->position_tick,previous_cycle=a->position_cycle;
  if(!VSP_Position(address,a)){
   if(a->overshoot_active || confirmed_z)return VSP_PollFailure(g,bit,address,SPF_POLL_POSITION_WINDOW,a,a->flags);
   if(zero_return)a->samples=0;return 0;
  }
  if(address==5U)VSP_RecordStationZ(g,a);
  if(a->overshoot_active){
   if(VSP_PickZAcceptHeight(g)){
    if(!VSP_PickZReachedHeight(a))
     return VSP_PollFailure(g,bit,address,SPF_POLL_POSITION_WINDOW,a,a->flags);
    if(fabsf(a->current-previous)>0.2f)a->samples=0U;
   }else if(!VSP_PositionWindow(g,a,bit,VSP_AxisCorridor(a)) ||
      (a->current-previous)*VEHICLE_LIFT_DOWN_SIGN>0.0f){
    return VSP_PollFailure(g,bit,address,SPF_POLL_POSITION_WINDOW,a,a->flags);
   }
   if(a->position_tick!=previous_tick)a->phase=2U;
   return 0U;
  }
  /* Keep watching confirmed Z while the other axes finish. */
  if(confirmed_z){
   if(!VSP_PickZReachedHeight(a))return VSP_PollFailure(g,bit,address,SPF_POLL_POSITION_WINDOW,a,a->flags);
   if(a->position_tick!=previous_tick)a->phase=2U;
   return 0U;
  }
  if(fabsf(a->current-a->goal)+0.2f<fabsf(previous-a->goal)){
   g->progress_ms=a->position_tick;
   if(g!=&vsp_group)vsp_group.progress_ms=a->position_tick;
  }
  /* 2026-11-08: the +/-2 deg overshoot window (0.55 mm) was tighter than the axis can hold -- the extension lands within ~1.7 mm of target and was being reported as a fault. Widen to 8 deg (2.2 mm) which still catches a runaway (670 deg). */
  /* 2026-11-08: measured stop overshoot after the 294.4 pulses/mm recalibration is
   * ~33 deg (1.0 mm) on a 100 mm move. 60 deg still catches the 670 deg runaway seen
   * earlier. */
  /* A rough-station tray descent hands off at the measured pickup height. */
  if(address==5U && g==&vsp_group && g->command.kind==SPF_CMD_TRANSFER &&
     g->command.axes_mask==SPF_LIFT && station_descent_z && S3_StationTrayPickupOwned() &&
     !rough_feedback && VSP_StationHeightReached(a))return 1U;
  if(!(station_descent_z && VSP_StationHeightReached(a)) &&
     !VSP_PositionWindow(g,a,bit,VSP_AxisCorridor(a))){
   if(address==5U)return VSP_PickZConfirmBegin(g,a,previous,previous_tick,previous_cycle);
   return VSP_PollFailure(g,bit,address,SPF_POLL_POSITION_WINDOW,a,a->flags);
  }
  a->phase=2;
   if(VehicleArm_PositionChainActive() && (a->flags&0x0dU)==1U &&
      !station_descent_z && !(address==5U && VSP_PickZAcceptHeight(g)) &&
      !(zero_return && VSP_SourceCenterPick(g)) &&
      fabsf(a->current-a->goal)<=(zero_return?SOURCE_EXTENSION_ZERO_DONE_DEG:
       (address==6U?SOURCE_EXTENSION_DONE_DEG:
        (g->command.lift_limit_pulses==SPF_STAGE3_MAX_LIFT_PULSES?22.5f:SOURCE_TOP_TOLERANCE_DEG)))){
    a->samples=1U;return 1U;
   }
   return 0;
 }
 if(a->overshoot_active){
  const float tolerance=g->command.lift_limit_pulses==SPF_STAGE3_MAX_LIFT_PULSES?22.5f:SOURCE_TOP_TOLERANCE_DEG;
  if(!VSP_Query(address,0x35,5) || s_rx.Data[1]>1U ||
     (!VSP_PickZAcceptHeight(g) && (uint32_t)xTaskGetTickCount()-a->overshoot_ms>=VSP_PICK_Z_CONFIRM_MS))
   return VSP_PollFailure(g,bit,address,SPF_POLL_POSITION_WINDOW,a,a->flags);
  if(!s_rx.Data[2] && !s_rx.Data[3] &&
     (VSP_PickZAcceptHeight(g)?VSP_PickZReachedHeight(a):fabsf(a->current-a->goal)<=tolerance))a->samples++;
  else a->samples=0U;
  a->phase=0U;
  if(a->samples<2U)return 0U;
  a->overshoot_active=0U;
  VSP_PickZConfirmEnd(a,VSP_PICK_Z_RECOVERED);
  return 1U;
 }
 if(confirmed_z){
  if(!VSP_Query(address,0x35,5) || s_rx.Data[1]>1U || s_rx.Data[2] || s_rx.Data[3])
   return VSP_PollFailure(g,bit,address,SPF_POLL_POSITION_WINDOW,a,a->flags);
  a->phase=0U;return 1U;
 }
 if(!VSP_Query(address,0x35,5) || ((zero_return || vsp_group.command.kind==SPF_CMD_STAGE3_TOUCHDOWN) && s_rx.Data[1]>1U)){
  if(zero_return){a->samples=0;a->phase=0;}return 0;
 }
 if(address==5U && s_rx.Data[1]<=1U && fabsf(a->goal-a->before)>.2f){
  uint32_t direction=a->goal<a->before,speed=((uint32_t)s_rx.Data[2]<<8)|s_rx.Data[3];
  g_lift_move_speed_raw[direction]=speed;
  if(speed>g_lift_move_peak_speed_raw[direction])g_lift_move_peak_speed_raw[direction]=speed;
  g_lift_move_speed_tick[direction]=(uint32_t)xTaskGetTickCount();
 }
 if(rough_feedback){
  const uint32_t now=(uint32_t)xTaskGetTickCount();
  const uint32_t arrived=s_rx.Data[1]<=1U && !s_rx.Data[2] && !s_rx.Data[3] &&
   (a->flags&0x0dU)==1U && now-a->position_tick<=150U &&
   fabsf(a->current-a->goal)<=22.5f;
  if(arrived && !(g->done&SPF_LIFT)){
   const uint32_t start=a->move[13]?g_source_parallel_sync_tick:vsp_z_start_ms;
   if(g->command.kind==SPF_CMD_TRANSFER){
    g_rough_z_pick_estimate_ms=VSP_AxisMotionMs(a);
    g_rough_z_pick_arrival_ms=now-start;
   }else{
    g_rough_z_place_estimate_ms=VSP_AxisMotionMs(a);
    g_rough_z_place_arrival_ms=now-start;
   }
  }
  a->phase=0U;return arrived;
 }
 /* Zero retraction must satisfy the same window used to admit rotation. */
 if(!s_rx.Data[2] && !s_rx.Data[3] && !(a->flags&0x0c) &&
    (vsp_group.command.kind==SPF_CMD_STAGE3_TOUCHDOWN?
     ((a->flags&2) && VSP_TouchdownArrived(a->before,a->current,a->move,(a->options&0x80U)?100U:10U)):
     (station_descent_z?VSP_StationHeightReached(a):
      (fabsf(a->current-a->goal)<=(zero_return?SOURCE_EXTENSION_ZERO_DONE_DEG:(address==6U?SOURCE_EXTENSION_DONE_DEG:(g->command.lift_limit_pulses==SPF_STAGE3_MAX_LIFT_PULSES?22.5f:SOURCE_TOP_TOLERANCE_DEG))) &&
      (fabsf(a->goal-a->before)<=.2f || (a->flags&2))))))a->samples++;else a->samples=0;
 a->phase=0;return a->samples>=((vsp_group.command.kind==SPF_CMD_PICK || (address==5U && Low_Busy()))?2U:1U);
}
static uint32_t VSP_Poll(void *context,uint32_t bit)
{
 SPF_Group *g=bit==SPF_DM?&vsp_group:VSP_StepperGroup();
 if(bit==SPF_LIFT && VSP_RoughZFeedback(g)){
  VSP_Axis *z=&vsp_axis[1];
  const uint32_t start=z->move[13]?g_source_parallel_sync_tick:vsp_z_start_ms;
  if(g==&vsp_carry_place && !vsp_carry_sent)return 0U;
  if(!(g->done&SPF_LIFT) && (uint32_t)xTaskGetTickCount()-start>=5000U)
   return VSP_PollFailure(g,bit,5U,SPF_POLL_POSITION_WINDOW,z,z->flags);
  return VSP_PollFeedback(context,bit);
 }
 if(g->command.kind==SPF_CMD_STAGE3_EMPTY_HANDOFF ||
    (g->command.kind==SPF_CMD_STAGE3_FAST_TRANSFER && g->delayed_mask==SPF_DM && bit==SPF_LIFT) ||
    !VSP_TimedMotion(g))return VSP_PollFeedback(context,bit);
 if(g==&vsp_carry_place && !vsp_carry_sent)return 0U;
 if(bit==SPF_DM){
  if(g_dm_jog_first_fault)return VSP_PollFailure(g,bit,0U,SPF_POLL_DM_FIRSTFAULT,0,0U);
  if(g_dm_jog_state==8U)return VSP_PollFailure(g,bit,0U,SPF_POLL_DM_STATE8,0,0U);
  if(g->command.carrier_yaw_arrival &&
     ((Low_Busy() && g->command.lift_limit_pulses==SPF_SOURCE_TASK_MAX_LIFT_PULSES) ||
      (g->command.axes_mask==SPF_DM && S3_StationWorkOwned()))){
   /* Confirm yaw at the carrier before releasing or lowering to pick. */
   const uint32_t other_axes=g->command.axes_mask&~SPF_DM;
   return (g->done&other_axes)==other_axes &&
    g_dm_point_latched_deg==g->command.goal.dm_deg &&
    g_dm_jog_state==7U && g_dm_jog_result==1U && g_dm_posvel_holding &&
    g_dm_can2_feedback_valid && g_dm_can2_motor_state==1U &&
    (uint32_t)xTaskGetTickCount()-g_dm_can2_feedback_tick<100U &&
    fabsf(g_dm_can2_logical_position_deg-g->command.goal.dm_deg)<=VEHICLE_CARRIER_YAW_DONE_DEG;
  }
 }else{
  const uint8_t address=bit==SPF_EXT?6U:5U;
  VSP_Axis *a=&vsp_axis[bit==SPF_EXT?0:1];
  /* The competition owner uses time for completion and samples only
   * explicit faults and travel bounds. It never calls the arrival poll. */
  if(a->phase==0U){
   if(VSP_Query(address,0x3aU,3U)){
    a->flags=s_rx.Data[1];
    if(!(a->flags&1U))return VSP_PollFailure(g,bit,address,SPF_POLL_AXIS_DISABLED,a,a->flags);
    if(a->flags&0x08U)return VSP_PollFailure(g,bit,address,SPF_POLL_AXIS_PROTECT,a,a->flags);
    if(a->flags&4U){
     if(address==5U)return VSP_PollFailure(g,bit,address,SPF_POLL_Z_STALL,a,a->flags);
     const uint32_t now=(uint32_t)xTaskGetTickCount();
     if(!a->stall_active){a->stall_active=1U;a->stall_ms=now;}
     else if(now-a->stall_ms>=SOURCE_EXTENSION_STALL_CONFIRM_MS)
      return VSP_PollFailure(g,bit,address,SPF_POLL_EXT_STALL_TIMEOUT,a,a->flags);
    }else a->stall_active=0U;
    a->phase=1U;
   }
  }else if(VSP_Position(address,a)){
   if(address==5U)VSP_RecordStationZ(g,a);
   if(!(address==5U && S3_StationWorkOwned() && VSP_ZDescending(a) &&
        VSP_StationHeightReached(a)) && !VSP_PositionWindow(g,a,bit,VSP_AxisCorridor(a)))
    return VSP_PollFailure(g,bit,address,SPF_POLL_POSITION_WINDOW,a,a->flags);
   a->phase=0U;
  }
 }
 return VSP_MotionDue(bit,(uint32_t)xTaskGetTickCount());
}

static uint32_t VSP_Stop(void *context,uint32_t bit)
{
 const uint8_t stop[4]={0xfe,0x98,0,0x6b};(void)context;
 if(bit==SPF_DM){
  if((vsp_group.command.kind==SPF_CMD_STAGE3_LOADED_RETURN ||
      vsp_group.command.kind==SPF_CMD_STAGE3_EMPTY_HANDOFF ||
      vsp_group.command.kind==SPF_CMD_STAGE3_CARRY_RISE ||
      vsp_group.command.kind==SPF_CMD_STAGE3_STORAGE_EXIT) && vsp_dm_posted){
   /* 让 CAN2 先清未消费的回收请求，再确认停机；不重复打断 STOP。 */
   if(!vsp_loaded_dm_stop){vsp_loaded_dm_stop=1U;g_dm_jog_request=3U;return 0U;}
   if(g_dm_jog_request || g_dm_jog_state==6U)return 0U;
   if(!g_dm_posvel_holding && g_dm_jog_state==8U && g_dm_jog_stop_result==1U)return 1U;
   g_dm_jog_request=3U;return 0U;
  }
  /* 常使能：到位保持时不下0xFD，下一动作可直接改目标。 */
  if(g_dm_posvel_holding && g_dm_jog_state==7U && g_dm_jog_result==1U && !g_dm_jog_request)return 1;
  if(g_dm_jog_state==8 && g_dm_jog_stop_result==1 && !g_dm_posvel_holding)return 1;
  if(g_dm_stage2_sync && g_dm_jog_state==6U)return 0; /* Await the existing in-flight STOP response. */
  if(g_dm_jog_request!=3U)g_dm_jog_request=3U;return 0;
 }
 return VehicleArm_Exchange(bit==SPF_EXT?6:5,stop,4,3,&s_rx)==1 && s_rx.Data[1]==2;
}
static uint32_t VSP_Clock(void *context){(void)context;return (uint32_t)xTaskGetTickCount();}
static uint32_t VehicleSourceParallel_Owns(void){return vsp_owned;}
uint32_t VehicleArm_SourceParallelAllowsBody(void)
{return vsp_owned && vsp_group.command.kind==SPF_CMD_ROUTE_AND_STOW && vsp_group.state<4;}
static void VehicleSourceParallel_Cancel(void){g_dm_initial_observe=0U;if(vsp_owned)SPF_GroupCancel(&vsp_group,2);}
static void VSP_ReleasePickDescent(uint32_t now)
{
 if(vsp_pick_lead_ms && vsp_group.state==2U &&
    (vsp_group.started&SPF_EXT) && !(vsp_group.started&SPF_LIFT) &&
    (uint32_t)(now-vsp_group.first_start_ms)>=vsp_pick_lead_ms)
  vsp_group.release_mask|=SPF_LIFT;
}
static uint32_t VSP_CarryYawReady(uint32_t now)
{
 if(VSP_TimedMotion(&vsp_group))
  return g_dm_stage3_empty_target_sent && VSP_MotionDue(SPF_DM,now);
 return g_dm_stage3_carry_target_feedback && g_dm_can2_feedback_valid &&
  (uint32_t)(now-g_dm_can2_feedback_tick)<100U && g_dm_can2_motor_state==1U &&
  !g_dm_jog_first_fault && g_dm_jog_state!=8U &&
  fabsf(g_dm_can2_logical_position_deg-vsp_group.command.goal.dm_deg)<=3.0f;
}
static uint32_t VSP_CarryOriginHealthy(uint8_t address)
{
 uint32_t speed,flags;
 if(!VSP_Query(address,0x3a,3))return 0U;
 if(VehicleArm_Stage3GroupStopPending())return 2U;
 flags=s_rx.Data[1];
 if(!(flags&1U) || (flags&0x0cU)){
  VSP_CarryFirst(VSP_CARRY_DIAG_FLAGS,address,0x3aU,1U,flags,0U,0U);return 2U;
 }
 if(address==6U && VehicleArm_PositionChainActive())return 1U;
 if(!VSP_Query(address,0x35,5))return 0U;
 if(VehicleArm_Stage3GroupStopPending())return 2U;
 speed=((uint32_t)s_rx.Data[2]<<8)|s_rx.Data[3];
 if(s_rx.Data[1]>1U){VSP_CarryFirst(VSP_CARRY_DIAG_SPEED,address,0x35U,1U,flags,speed,0U);return 2U;}
 /* 合法非零速度表示尚未停稳；等待下一轮复读，不广播。 */
 if(speed){
  g_vsp_carry_wait_speed_count++;g_vsp_carry_wait_speed_node=address;g_vsp_carry_wait_speed_raw=speed;return 0U;
 }
 return 1U;
}
static uint32_t VSP_CarryOriginWithin(const VSP_Axis *a,float origin,float origin_window,
                                     float endpoint_window,uint32_t scale)
{
 uint32_t units=((uint32_t)a->move[8]<<24)|((uint32_t)a->move[9]<<16)|
                ((uint32_t)a->move[10]<<8)|a->move[11];
 float delta=(a->move[1]?-1.0f:1.0f)*(float)units/(float)scale;
 /* 缓存为相对位移：按最新原点换算落点，复用该轴原到位窗口。 */
 return fabsf(a->current-origin)<=origin_window &&
        fabsf((a->move[12]==1U?delta:a->current+delta)-a->goal)<=endpoint_window;
}
static void VSP_WatchReleased(const SPF_Group *g)
{
 uint32_t k,bit;
 for(k=0U;k<2U;k++){
  bit=k==0U?SPF_EXT:SPF_LIFT;
  if(!(g->started&bit))continue;
  vsp_watch_axis[k]=vsp_axis[k];
  vsp_watch_group[k]=*g;
  vsp_watch_corridor[k]=VSP_AxisCorridor(&vsp_axis[k]);
  if(bit==SPF_LIFT)
   vsp_watch_station_descent_z=S3_StationWorkOwned() && VSP_ZDescending(&vsp_axis[k]);
  vsp_watch_axis[k].phase=0U;vsp_watch_mask|=bit;
 }
}
static void VSP_CarryService(void)
{
 uint32_t now=(uint32_t)xTaskGetTickCount();
 if(vsp_group.state==4U){
  if(vsp_group.fault==3U)VSP_CarryFirst(VSP_CARRY_DIAG_TIMEOUT,g_vsp_carry_wait_speed_node,
     0U,0U,0U,g_vsp_carry_wait_speed_raw,0U);
  return;
 }
 if(vsp_group.timeout_ms && (uint32_t)(now-vsp_group.progress_ms)>=vsp_group.timeout_ms){
  VSP_CarryFirst(VSP_CARRY_DIAG_TIMEOUT,g_vsp_carry_wait_speed_node,0U,0U,0U,g_vsp_carry_wait_speed_raw,0U);
  SPF_GroupCancel(&vsp_group,3U);return;
 }
 if(VehicleArm_Stage3GroupStopPending()){SPF_GroupCancel(&vsp_group,2U);return;}
 if(!vsp_carry_leg){
  const uint32_t timed=VSP_TimedMotion(&vsp_group);
  if((timed?(!VSP_MotionDue(SPF_EXT,now) || !VSP_MotionDue(SPF_LIFT,now)):
      ((vsp_group.done&(SPF_EXT|SPF_LIFT))!=(SPF_EXT|SPF_LIFT))) || !VSP_CarryYawReady(now))return;
  /* X/Z 原命令已结束；下一段用新的读数计算相对位移。DM 继续由原组轮询。 */
  VSP_WatchReleased(&vsp_group);
  memset(vsp_axis,0,sizeof(vsp_axis));
  vsp_carry_leg=vsp_pick_sync=1U;vsp_pick_queued=vsp_carry_origin_sampled=0U;
  vsp_carry_place.begin_ms=vsp_carry_place.progress_ms=now;
 }
 SPF_GroupService(&vsp_carry_place);
 if(vsp_carry_place.state==4U){SPF_GroupCancel(&vsp_group,vsp_carry_place.fault);return;}
 if(!vsp_carry_sent && vsp_pick_queued==(SPF_EXT|SPF_LIFT) &&
    VSP_CarryYawReady((uint32_t)xTaskGetTickCount())){
  VSP_Axis *x=&vsp_axis[0],*z=&vsp_axis[1];uint32_t healthy;
  if(!VSP_TimedMotion(&vsp_group)){
   const uint32_t scale=g_lift_ruler_controller.top_scale;
   vsp_carry_origin_sampled=0U;
   healthy=VSP_CarryOriginHealthy(5U);
   if(VehicleArm_Stage3GroupStopPending()){SPF_GroupCancel(&vsp_group,2U);return;}
   if(!healthy)return;
   if(healthy==2U){SPF_GroupCancel(&vsp_group,6U);return;}
   healthy=VSP_CarryOriginHealthy(6U);
   if(VehicleArm_Stage3GroupStopPending()){SPF_GroupCancel(&vsp_group,2U);return;}
   if(!healthy)return;
   if(healthy==2U){SPF_GroupCancel(&vsp_group,6U);return;}
   /* 两轴确认零速后，才读取本次广播前的起点。 */
   healthy=VSP_Position(5U,z);
   if(VehicleArm_Stage3GroupStopPending()){SPF_GroupCancel(&vsp_group,2U);return;}
   if(!healthy)return;
   vsp_carry_origin_sampled|=SPF_LIFT;
   healthy=VSP_Position(6U,x);
   if(VehicleArm_Stage3GroupStopPending()){SPF_GroupCancel(&vsp_group,2U);return;}
   if(!healthy)return;
   vsp_carry_origin_sampled|=SPF_EXT;
   now=(uint32_t)xTaskGetTickCount();
   if((uint32_t)(now-z->position_tick)>150U || (uint32_t)(now-x->position_tick)>150U ||
      !VSP_CarryYawReady(now))return;
   if(!VSP_CarryOriginWithin(x,g_extension_home_reference_deg,SOURCE_EXTENSION_ZERO_DONE_DEG,
       vsp_carry_place.command.goal.extension_mm==0.0f?SOURCE_EXTENSION_ZERO_DONE_DEG:SOURCE_EXTENSION_DONE_DEG,
       (x->options&0x80U)?100U:10U)){
    VSP_CarryFirst(VSP_CARRY_DIAG_ORIGIN,6U,0x36U,1U,0U,0U,0U);SPF_GroupCancel(&vsp_group,6U);return;
   }
   if((scale!=10U && scale!=100U) ||
      !VSP_CarryOriginWithin(z,(float)g_lift_ruler_controller.safe_position_raw/(float)scale,
       SOURCE_TOP_TOLERANCE_DEG,22.5f,scale)){
    VSP_CarryFirst(VSP_CARRY_DIAG_ORIGIN,5U,0x36U,1U,0U,0U,0U);SPF_GroupCancel(&vsp_group,6U);return;
   }
  }
  if(VehicleArm_Stage3GroupStopPending()){SPF_GroupCancel(&vsp_group,2U);return;}
  healthy=CAN1_StartQueuedSourceAxes();
  if(healthy!=1U){VSP_CarryFirst(VSP_CARRY_DIAG_BROADCAST,0U,0xffU,0U,0U,0U,healthy);
   SPF_GroupCancel(&vsp_group,6U);return;
  }
  vsp_watch_mask&=~(SPF_EXT|SPF_LIFT);
  vsp_carry_sent=1U;g_source_parallel_sync_tick=(uint32_t)xTaskGetTickCount();
 }
}
static void VSP_ReleaseStoppedGroup(void)
{
 if(VehicleArm_PositionChainActive())VSP_WatchReleased(VSP_StepperGroup());
 if(vsp_group.command.axes_mask&SPF_EXT)StartupAxes_SetExtensionHoldTarget(vsp_axis[0].goal);
 g_dm_initial_observe=g_dm_stage2_sync=g_dm_parallel_group_active=g_dm_parallel_group_go=0;
 g_vehicle_arm_axis_owned=g_vehicle_arm_dm_owned=0;
 g_vehicle_arm_state=2;
 vsp_owned=0;
}

static void VSP_ObservePositionArrivals(void)
{
 SPF_Group *g=VSP_StepperGroup();uint32_t bit;
 if(!VehicleArm_PositionChainActive() || g->state==4U)return;
 /* Position arrival advances the business chain, but does not switch off
  * the fault observer while another axis in the group is still running. */
 for(bit=SPF_EXT;bit<=SPF_LIFT;bit<<=1)if((g->started&g->done&bit) &&
    VSP_Poll(NULL,bit)==2U){SPF_GroupCancel(&vsp_group,7U);return;}
}
#if APP_ZONE2_MISSION_ENABLE
volatile uint32_t g_source_side_unsent_stop_mask;
/* A wheel-staging failure precedes arm preparation; a pre-mailbox
 * failure leaves X/Z queued but cannot release them. Do not infer
 * non-transmission from a timeout after submission. Keep DM STOP. */
static void VSP_CloseUnsentSourceSteppers(void)
{
 PowerCommandStatus power;
 uint32_t skipped;
 if(vsp_group.state!=4U || vsp_group.command.kind!=SPF_CMD_PICK ||
    vsp_group.command.lift_limit_pulses!=SPF_SOURCE_TASK_MAX_LIFT_PULSES ||
    g_startup_axes_vm_request)return;
 if(!SC_SideBroadcastNotSubmitted() &&
    (!SC_SideStagingFailed() || vsp_group.prepared || vsp_group.started))return;
 Power_ReadCommandStatus(&power);
 if(power.active)return;
 skipped=vsp_group.stop_mask&(SPF_EXT|SPF_LIFT);
 g_source_side_unsent_stop_mask|=skipped;
 vsp_group.stop_mask&=~skipped;
}
#endif

static void VehicleSourceParallel_Service(void)
{
 uint32_t state;
 if(!vsp_owned)return;
 if(!SingleTeach_ReferencesReady() && vsp_group.state!=4)SPF_GroupCancel(&vsp_group,8);
 if((vsp_group.command.kind==SPF_CMD_STAGE3_LOADED_RETURN || VehicleArm_Stage3CarryActive()) && vsp_group.state!=4U){
  if(VehicleArm_Stage3GroupStopPending())SPF_GroupCancel(&vsp_group,2U);
  else if(!vsp_dm_posted && vsp_loaded_sync_sent){
   uint32_t now=(uint32_t)xTaskGetTickCount();
   /* Z 到位后组不再轮询；等旋转反馈恢复时只读刷新位置。 */
   if((vsp_group.done&SPF_LIFT) && (uint32_t)(now-vsp_axis[1].position_tick)>150U &&
      (!vsp_group.timeout_ms || (uint32_t)(now-vsp_group.progress_ms)<vsp_group.timeout_ms) && g_dm_can2_feedback_valid &&
      (uint32_t)(now-g_dm_can2_feedback_tick)<100U)
    (void)VSP_Position(5U,&vsp_axis[1]);
   if(VehicleArm_Stage3GroupStopPending())SPF_GroupCancel(&vsp_group,2U);
   else if(VSP_LoadedReturnHeightReady((uint32_t)xTaskGetTickCount()))vsp_group.release_mask|=SPF_DM;
  }
 }
 if(VehicleArm_Stage3EmptyHandoffActive() && vsp_group.state!=4U){
  if(VehicleArm_Stage3GroupStopPending())SPF_GroupCancel(&vsp_group,2U);
  else if(vsp_group.done&SPF_LIFT)vsp_group.release_mask|=SPF_DM;
 }
 if(vsp_group.command.kind==SPF_CMD_STAGE3_STORAGE_EXIT && vsp_group.state!=4U){
  if(VehicleArm_Stage3GroupStopPending())SPF_GroupCancel(&vsp_group,2U);
  else if(!vsp_dm_posted){
   uint32_t now=(uint32_t)xTaskGetTickCount();
   if((vsp_group.done&SPF_LIFT) && (uint32_t)(now-vsp_axis[1].position_tick)>150U)
    (void)VSP_Position(5U,&vsp_axis[1]);
   if(VehicleArm_Stage3GroupStopPending())SPF_GroupCancel(&vsp_group,2U);
   else if(VSP_StorageExitHeightReady((uint32_t)xTaskGetTickCount()))vsp_group.release_mask|=SPF_DM;
  }
 }
 VSP_ReleasePickDescent((uint32_t)xTaskGetTickCount());
 VSP_ObservePositionArrivals();
#if APP_ZONE2_MISSION_ENABLE
 VSP_CloseUnsentSourceSteppers();
#endif
 /* Cached return frames are not started. Keep fault sampling live, but
  * do not poll them for completion or let the generic scheduler send twice. */
 if(vsp_return_pending && vsp_group.state!=4U){
  uint32_t bit;
  for(bit=SPF_EXT;bit<=SPF_LIFT;bit<<=1)
   if((vsp_pick_queued&bit) && VSP_Poll(NULL,bit)==2U){
    SPF_GroupCancel(&vsp_group,7U);break;
   }
 }
 if(!vsp_return_pending || vsp_group.state==4U)SPF_GroupService(&vsp_group);
 if(VehicleArm_Stage3CarryActive())VSP_CarryService();
 state=vsp_group.state;
 if(VehicleArm_Stage3CarryActive() && state==3U && vsp_carry_place.state!=3U)state=2U;
 g_source_parallel_state=state;g_source_parallel_cause=vsp_group.fault;
 g_source_parallel_started_mask=vsp_group.started;
 g_source_parallel_done_mask=VehicleArm_Stage3CarryActive()?
  ((vsp_group.done&SPF_DM)|vsp_carry_place.done):vsp_group.done;
 g_source_parallel_stop_mask=vsp_group.stop_mask;
 g_source_parallel_start_skew_ms=vsp_group.last_start_ms-vsp_group.first_start_ms;
 if(state==3U){
  VSP_ReleaseStoppedGroup();
 }else if(vsp_group.state==4){
  if(vsp_axis[1].overshoot_active)VSP_PickZConfirmEnd(&vsp_axis[1],VSP_PICK_Z_FAILED);
  g_dm_initial_observe=0U;g_vehicle_arm_state=3;g_vehicle_arm_cause=vsp_group.fault;
  if(!vsp_group.stop_mask){g_vehicle_arm_axis_owned=g_vehicle_arm_dm_owned=0;g_dm_initial_observe=g_dm_stage2_sync=g_dm_parallel_group_active=g_dm_parallel_group_go=0;vsp_owned=0;}
 }
}
#else
uint32_t VehicleArm_PositionChainActive(void){return 0U;}
static uint32_t VehicleSourceParallel_Owns(void){return 0;}
static void VehicleSourceParallel_Cancel(void){}
static void VehicleSourceParallel_Service(void){}
uint32_t VehicleArm_SourceParallelAllowsBody(void){return 0;}
uint32_t VehicleArm_Stage3EmptyHandoffActive(void){return 0U;}
uint32_t VehicleArm_Stage3CarryActive(void){return 0U;}
uint32_t VehicleArm_Stage3EmptyTargetPosted(float goal){(void)goal;return 0U;}
uint32_t VehicleArm_Stage3GroupStopPending(void){return 0U;}
#endif
uint32_t VehicleArm_BeginSourceParallel(const SPF_Command *command,uint32_t sweep_verified,uint32_t driving_stow_verified)
{
#if APP_MOTOR_OFFLINE_ONLY
 (void)command;(void)sweep_verified;(void)driving_stow_verified;return 0;
#else
 SPF_GroupIO io={0,VSP_Prepare,VSP_Start,VSP_Poll,VSP_Stop,VSP_Clock};ChassisAutoStatus body;
 /* V5 sequence: finish the pickup group before starting the transfer. */
 const uint32_t handoff=0U;
 if(!command || (!handoff && (VehicleArm_Busy() || vsp_owned)) || !SingleTeach_ReferencesReady() ||
  !g_extension_home_reference_valid || !g_vehicle_lift_reference_valid)return 0;
 (void)ChassisAuto_ReadStatus(&body);
 if(body.active && !(command->kind==SPF_CMD_ROUTE_AND_STOW && driving_stow_verified==1)
#if APP_ZONE2_MISSION_ENABLE
    && !RegionDispatch_ParallelAxesAllowed(command->axes_mask,command->goal.dm_deg,command->goal.extension_mm)
#endif
   )return 0;
 if(!body.active && body.cause)return 0;
 /* Planner/mission supplies verified trajectory, current run/profile and
  * references. No key or Watch path can grant these in this candidate. */
 /* 2026-11-08: a previous transfer fault left vsp_group.state==4 forever -- vsp_owned
  * was already cleared, so Cancel never ran and every later IT3 was rejected with
  * it_cause=7 until a full board reset. Reset the group instead of dead-ending. */
 if(vsp_group.state==4U){memset(&vsp_group,0,sizeof(vsp_group));}
 /* 2026-11-08: start skew was 20ms but a node6 frame + ack costs ~80ms, so every
 * transfer tripped SPF_GroupCancel(5). 90ms stays inside the SPF_GroupBegin limit
 * (<=100) while leaving room for the Emm_V5 ack. */
 if(handoff){
  SPF_Group next={0};
  if(!SPF_GroupBegin(&next,command,&io,sweep_verified,90,VEHICLE_AXIS_TIMEOUT_MS))return 0;
  /* Replace the current pickup in the same CAN owner without reporting it
   * completed or releasing the mechanism between the two commands. */
  if(vsp_owned)VSP_WatchReleased(&vsp_group);
  vsp_group=next;
  g_dm_parallel_group_active=g_dm_parallel_group_go=0U;
 }else if(!SPF_GroupBegin(&vsp_group,command,&io,sweep_verified,90,VEHICLE_AXIS_TIMEOUT_MS))return 0;
 vsp_return_pending=handoff;
#if APP_ZONE2_MISSION_ENABLE
 if(AppZone2_StationApproaching()){
  extern volatile uint32_t g_region_prepare_started_ms;
  extern volatile float g_region_prepare_started_remaining_mm,g_zone2_station_remaining_mm;
  g_region_prepare_started_ms=(uint32_t)xTaskGetTickCount();
  g_region_prepare_started_remaining_mm=g_zone2_station_remaining_mm;
 }
#endif
 g_source_parallel_poll_first.valid=0U; /* Accepted new command only; STOP never overwrites the first failure. */
 vsp_observe_handoff=vsp_pick_queued=g_source_parallel_sync_tick=g_dm_initial_observe=g_dm_stage2_sync=0U;
 vsp_pick_sync=command->kind==SPF_CMD_STAGE3_LOADED_RETURN;
 vsp_storage_exit_sequence=command->kind==SPF_CMD_STAGE3_STORAGE_EXIT?command->sequence:0U;
 vsp_loaded_sync_sent=vsp_loaded_z_cycle=vsp_loaded_dm_stop=0U;
 vsp_carry_leg=vsp_carry_sent=vsp_lift_start_cycle=0U;
 memset(&vsp_carry_place,0,sizeof(vsp_carry_place));
 if(command->kind==SPF_CMD_STAGE3_CARRY_RISE)g_dm_stage3_carry_target_feedback=0U;
 if(command->kind==SPF_CMD_STAGE3_EMPTY_HANDOFF || command->kind==SPF_CMD_STAGE3_CARRY_RISE)g_dm_stage3_empty_target_sent=0U;
 vsp_pick_lead_ms=0U;
 if(!handoff)memset(vsp_axis,0,sizeof(vsp_axis));
 vsp_dm_posted=0;vsp_fast_lift=0U;vsp_owned=1;
 g_source_parallel_state=1;g_source_parallel_cause=0;g_source_parallel_started_mask=0;
 g_source_parallel_done_mask=g_source_parallel_stop_mask=g_source_parallel_start_skew_ms=0;
 g_vehicle_arm_dm_owned=g_dm_integrated_owner=1;g_vehicle_arm_axis_owned=6;
 g_vehicle_arm_state=1;g_vehicle_arm_cause=0;return 1;
#endif
}

uint32_t VehicleArm_BeginStage3CarryPlace(const SPF_Command *rise,const SPF_Command *place)
{
#if APP_MOTOR_OFFLINE_ONLY
 (void)rise;(void)place;return 0U;
#else
 SPF_Group staged={0};SPF_GroupIO io={0,VSP_Prepare,VSP_Start,VSP_Poll,VSP_Stop,VSP_Clock};
 if(!rise || !place || rise->kind!=SPF_CMD_STAGE3_CARRY_RISE ||
    place->kind!=SPF_CMD_STAGE3_CARRY_PLACE || rise->sequence!=place->sequence ||
    rise->run_id!=place->run_id || rise->goal.dm_deg!=place->goal.dm_deg ||
    !(place->goal.lift_pulses>rise->goal.lift_pulses) ||
    !SPF_GroupBegin(&staged,place,&io,1U,90U,VEHICLE_AXIS_TIMEOUT_MS) ||
    !VehicleArm_BeginSourceParallel(rise,1U,0U))return 0U;
 g_vsp_carry_first_node=g_vsp_carry_first_command=g_vsp_carry_first_exchange=0U;
 g_vsp_carry_first_flags=g_vsp_carry_first_speed_raw=g_vsp_carry_first_broadcast_result=0U;
 g_vsp_carry_first_sequence=g_vsp_carry_first_stage=0U;
 g_vsp_carry_wait_speed_count=g_vsp_carry_wait_speed_node=g_vsp_carry_wait_speed_raw=0U;
 vsp_carry_place=staged;vsp_fast_lift=1U;return 1U;
#endif
}

uint32_t VehicleArm_Stage3LiftDepthFresh(uint32_t sequence,float *depth)
{
#if APP_MOTOR_OFFLINE_ONLY
 (void)sequence;(void)depth;return 0U;
#else
 VSP_Axis *z=&vsp_axis[1];uint32_t scale=g_lift_ruler_controller.top_scale;
 if(!depth || vsp_group.command.sequence!=sequence || vsp_group.state==4U ||
    !(vsp_group.started&SPF_LIFT) || z->position_cycle==vsp_lift_start_cycle ||
    (uint32_t)((uint32_t)xTaskGetTickCount()-z->position_tick)>150U ||
    (scale!=10U && scale!=100U))return 0U;
 *depth=(float)(z->position_raw-g_lift_ruler_controller.top_position_raw)*
        VEHICLE_LIFT_DOWN_SIGN*(3200.0f/(360.0f*(float)scale));
 return 1U;
#endif
}

uint32_t VehicleArm_SourceParallelCanAllowed(uint8_t address,const uint8_t *q,uint32_t n)
{
#if APP_MOTOR_OFFLINE_ONLY
 (void)address;(void)q;(void)n;return 0U;
#else
 uint32_t bit;VSP_Axis *a;SPF_Group *g=VSP_StepperGroup();
 if(!vsp_owned || !q || !n)return 0U;
 if((address==0U || q[0]==0xfdU) && VehicleArm_Stage3GroupStopPending())return 0U;
 if(address==0U)return vsp_pick_sync && vsp_pick_queued &&
  vsp_pick_queued==VSP_QueuedAxes(g) &&
  ((vsp_return_pending && g==&vsp_group && g->state==1U && !g->started &&
     g->prepared==VSP_QueuedAxes(g) && g->delayed_mask==SPF_DM) ||
   (g==&vsp_carry_place && !vsp_carry_sent && g->state==2U && g->started==(SPF_EXT|SPF_LIFT)) ||
   (g->state==1U && g->started==g->command.axes_mask) ||
   ((vsp_group.state==2U || (vsp_group.state==1U &&
     (vsp_group.command.kind==SPF_CMD_STAGE3_LOADED_RETURN ||
      vsp_group.command.kind==SPF_CMD_STAGE3_FAST_TRANSFER ||
      (vsp_group.command.kind==SPF_CMD_STAGE3_STORAGE_EXIT && !vsp_group.command.storage_return)))) &&
    vsp_group.delayed_mask==SPF_DM && vsp_group.started==(SPF_EXT|SPF_LIFT))) && n==3U &&
  q[0]==0xffU && q[1]==0x66U && q[2]==0x6bU;
 if(address!=5U && address!=6U)return 0U;
 bit=address==6U?SPF_EXT:SPF_LIFT;a=&vsp_axis[address==6U?0:1];
 if(!(g->command.axes_mask&bit))return 0U;
 if(n==5U && q[0]==0xf3 && q[1]==0xab && q[2]==1 && q[3]==0 && q[4]==0x6b)
  return (g->state==1U || (g->delayed_mask && g->state==2U)) && a->phase==3U;
 if(address==6U && n==11U && q[0]==0xfdU)
  return g->state==1U && (g->started&bit) && !memcmp(q,a->move,11U);
 if(vsp_return_pending && g==&vsp_group && g->state==1U && !g->started)
  return n==15U && (g->prepared&bit) && !(vsp_pick_queued&bit) &&
   q[12]==1U && q[13]==1U && !memcmp(q,a->move,15U);
 return n==15U && (g->state==1U || (g->delayed_mask && g->state==2U)) && (g->started&bit) && !memcmp(q,a->move,15U);
#endif
}

uint32_t VehicleArm_SourceParallelAbsoluteAscent(void)
{
#if APP_MOTOR_OFFLINE_ONLY
 return 0U;
#else
 return vsp_owned && (VSP_StepperGroup()->command.axes_mask&SPF_LIFT) &&
  (vsp_axis[1].goal-vsp_axis[1].before)*VEHICLE_LIFT_DOWN_SIGN<0.0f;
#endif
}
