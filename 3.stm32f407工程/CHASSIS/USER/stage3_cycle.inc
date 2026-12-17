/* Third-region execution: single initial alignment, then wheel hold and three
 * serial pick/place paths. Unknown calibration remains pending, never guessed.
 * state10/11 are manual bench loading/wait-for-transfer, not competition mode.
 * All failures use existing IT/Body STOP; no new fault thresholds are added. */
#include "../../USER/vehicle_parameters.h"
volatile uint32_t g_stage3_request,g_stage3_state,g_stage3_fault;
volatile uint32_t g_stage3_run,g_stage3_pose,g_stage3_item,g_stage3_phase;
volatile uint32_t g_stage3_timeout_release;
volatile uint32_t g_stage3_align_done,g_stage3_config_ready,g_stage3_rejected;
volatile uint32_t g_stage3_replay_enable,g_stage3_replay_state,g_stage3_replay_step;
volatile uint32_t g_stage3_integrated_compensation=1U;
volatile uint32_t g_stage3_replay_run;
static uint32_t s3_replay_expected,s3_replay_previous,s3_replay_session,s3_replay_rejected,s3_replay_lock_cycle;
/* Bounded retry for a transiently-rejected mission start request (2026-12-17). */
#define S3_START_RETRY_MS 800U
static uint32_t s3_start_retry,s3_start_retry_tick;
uint32_t Stage3_StartPending(void){return s3_start_retry;}
#if VEHICLE_STAGE3_PROFILE_PRESET_ENABLE || VEHICLE_STAGE3_STANDALONE_ENABLE
volatile float g_stage3_carrier_yaw=VEHICLE_STAGE3_STANDALONE_CARRIER_DEG,g_stage3_pick_depth=VEHICLE_STAGE3_STANDALONE_PICK_PULSES;
volatile float g_stage3_target_yaw[3]=VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG;
volatile float g_stage3_target_x[3]=VEHICLE_STAGE3_STANDALONE_RING_X_MM;
volatile float g_stage3_target_depth[3]=VEHICLE_STAGE3_STANDALONE_PLACE_PULSES;
volatile float g_stage3_recovery_depth[3]=VEHICLE_STAGE3_STANDALONE_RECOVER_PULSES;
volatile float g_stage3_observe_yaw=VEHICLE_STAGE3_STANDALONE_OBSERVE_DEG;
#else
volatile float g_stage3_carrier_yaw=36.5f,g_stage3_pick_depth=-1.0f;
volatile float g_stage3_target_yaw[3]={-1.0f,180.0f,-1.0f};
volatile float g_stage3_target_x[3]={-1.0f,0.0f,-1.0f};
volatile float g_stage3_target_depth[3]={-1.0f,-1.0f,-1.0f};
volatile float g_stage3_recovery_depth[3]={-1.0f,-1.0f,-1.0f};
volatile float g_stage3_observe_yaw=180.0f;
#endif
#if VEHICLE_STAGE3_STANDALONE_ENABLE
volatile uint32_t g_stage3_colors[3]=VEHICLE_STAGE3_STANDALONE_COLORS;
volatile uint32_t g_stage3_positions[3]=VEHICLE_STAGE3_STANDALONE_RINGS;
volatile uint32_t g_stage3_slot_colors[3]=VEHICLE_STAGE3_STANDALONE_SLOTS,g_stage3_task_run=1U,g_stage3_task_batch=1U;
volatile uint32_t g_stage3_cycle_mode=1U;
#else
volatile uint32_t g_stage3_colors[3]={2U,1U,5U},g_stage3_positions[3]={1U,2U,3U};
/* Explicit bench inventory; normal mission binds committed real inventory. */
volatile uint32_t g_stage3_slot_colors[3]={2U,1U,5U},g_stage3_task_run,g_stage3_task_batch;
volatile uint32_t g_stage3_cycle_mode;
#endif
volatile uint32_t g_stage3_teach_sequence,g_stage3_teach_saved_sequence;
volatile uint32_t g_stage3_test_first_item,g_stage3_test_count=3U;
volatile uint32_t g_stage3_teach_request,g_stage3_teach_result;
/* result:0 idle,1 saved,2 pending real DM feedback,3 not-ready/cancelled. */
volatile uint32_t g_stage3_teach_missing,g_stage3_teach_dm_source,g_stage3_teach_z_source;
volatile float g_stage3_teach_measured_x=-1.0f;
volatile float g_stage3_actual_yaw,g_stage3_actual_x,g_stage3_actual_depth,g_stage3_actual_z_mm;
volatile uint32_t g_stage3_rx,g_stage3_rx_bad,g_stage3_tx,g_stage3_body_steps;
volatile int32_t g_stage3_right_um,g_stage3_forward_um,g_stage3_yaw_mdeg;
volatile uint32_t g_stage3_error_norm_um,g_stage3_motion_unusable;
volatile int32_t g_stage3_error_yaw_mdeg;
extern volatile float g_source_align_turn_deg;
static uint32_t s3_preclose_started,s3_preclose_tick,s3_tray_grip_sent,s3_tray_grip_tick;
volatile uint32_t g_stage3_tray_prefetch_item,g_stage3_tray_prefetch_writes;
static uint32_t s3_tray_valid,s3_low_handoff;
/* V5.14.23 rotation entry protection and bounded extension re-home. */
#define S3_EXT_REHOME_MAX_TRIES 3U
volatile uint32_t g_extension_rehome_count;
volatile float g_extension_rehome_last_deg;
static uint32_t s3_ext_rehome_tries;
static uint32_t s3_ext_rehome_pending;
static uint32_t s3_returned_to_tray;
static uint32_t S3_RotateNeedsRehome(void)
{
 if(!g_startup_extension_feedback_valid)return 0U;
 if(fabsf(g_startup_extension_current_deg-g_extension_home_reference_deg)<=
    SOURCE_EXTENSION_ZERO_DONE_DEG){s3_ext_rehome_tries=0U;return 0U;}
 if(s3_ext_rehome_tries>=S3_EXT_REHOME_MAX_TRIES)return 0U;
 s3_ext_rehome_tries++;g_extension_rehome_count++;
 g_extension_rehome_last_deg=g_startup_extension_current_deg;
 return 1U;
}
static uint32_t s3_departure_tray_ticket,s3_departure_tray_batch,s3_departure_tray_color,s3_departure_tray_slot;
volatile uint32_t g_stage3_fast_align_tick,g_stage3_fast_place_tick,g_stage3_fast_recover_tick;
volatile uint32_t g_stage3_fast_timing_mask;
static uint32_t s3_fine_pose,s3_fine_run,s3_fine_request;
static uint32_t s3_pending,s3_wait_tick,s3_loader_slot,s3_loader_dwell,s3_step_seq;
static uint32_t s3_valid,s3_seq,s3_rx_tick,s3_age,s3_active,s3_used,s3_last_byte,s3_tx_tick;
static uint32_t s3_first,s3_count,s3_colors[3],s3_positions[3],s3_slots[3];
static float s3_pick,s3_carrier,s3_yaw[3],s3_x[3],s3_depth[3];
/* Rough-ring recovery Z is separate from the loaded ring release Z. */
/* 0 three-place baseline; 1 rough round-trip; 2 storage stack. */
volatile uint32_t g_stage3_locked_run;
volatile uint32_t g_stage3_first_colors[3],g_stage3_first_positions[3],g_stage3_first_mapping_valid;
static uint32_t s3_cycle_mode,s3_locked_top_scale,s3_module_run,s3_storage_exit_done;
static uint32_t s3_stream_started;
#if APP_ZONE2_MISSION_ENABLE
#include "v9.h"
#endif
static int64_t s3_locked_top_raw;
static float s3_locked_extension_home;
volatile uint32_t g_stage3_placed_count,g_stage3_recovered_count;
static uint32_t s3_round_trip;
static uint32_t s3_ring_grip_sent,s3_ring_grip_tick;
static float s3_recovery_depth[3];
static float s3_slot_release_base;
static uint32_t s3_slot_lower_sequence,s3_slot_lower_item;
static float S3_SafeTopPulses(void);
#define S3_SYNC_RETURN_PHASE 12U
#define S3_RECOVER_FIRST_PHASE 17U
#define S3_TASK_OPEN_DEG 133.0f
#define S3_TASK_PRECLOSE_DEG 85.0f
#define S3_TASK_CLAMP_DEG VEHICLE_GRIP_CLOSE_DEG
#define S3_TRAY_CLAMP_DEG VEHICLE_GRIP_CLOSE_DEG
#define S3_TASK_RELEASE_DEG 85.0f
static char s3_input[192];
#define S3_STATIC_XY_SPREAD_UM 2000U
volatile uint32_t g_stage3_vision_quality_present,g_stage3_vision_xy_spread_um;
volatile uint32_t g_stage3_vision_yaw_spread_mdeg,g_stage3_vision_reason;
volatile uint32_t g_stage3_edge_turn_present;
volatile int32_t g_stage3_edge_turn_mdeg;
extern volatile uint32_t g_lift_diag_request,g_lift_diag_cycle,g_lift_diag_done,g_lift_diag_result[6];
extern volatile uint32_t g_lift_diag_raw[6][8];
static uint32_t s3_teach_pending,s3_teach_dm_cycle,s3_teach_dm_tick,s3_teach_holding;
static float s3_teach_z,s3_teach_x;

uint32_t Stage3_Owns(void)
{return g_region_dispatch_area==3U && g_stage3_state!=0U;}
uint32_t Stage3_PositionChainActive(void)
{return Stage3_Owns() && g_stage3_state==5U && !g_stage3_fault;}

uint32_t Stage3_FineMotionOwned(uint32_t request)
{return Stage3_Owns() && g_stage3_state==3U && !g_stage3_align_done &&
 s3_fine_pose==g_stage3_pose && s3_fine_run==g_stage3_run && s3_fine_request==request &&
 s3_step_seq==g_source_align_command_seq;}
uint32_t Stage3_FineTurnAllowed(void)
{return g_region_dispatch_area==3U && g_stage3_state==3U && !g_stage3_align_done;}
/* Called only after IT3 reports its real DM start; 600ms is the existing settle. */
static uint32_t S3_PrecloseOnDmStarted(void)
{
 if(!Stage3_Owns() || g_stage3_state!=5U || g_stage3_phase!=3U ||
    s3_pending!=3U || s3_preclose_started || s3_round_trip)return 1U;
 if(jiazhua(s3_module_run?S3_TASK_PRECLOSE_DEG:85.0f)!=1U)return 0U;
 s3_preclose_started=1U;s3_preclose_tick=(uint32_t)xTaskGetTickCount();return 1U;
}
/* Last stage, sequence and stop check (1 braking, 2 busy, 3 recheck, 4 lock) per ticket. */
volatile uint32_t g_ring_review[6][3];
static void S3_Pose(void)
{
 s3_tx_tick=(uint32_t)xTaskGetTickCount()-100U;
 if(++g_stage3_pose==0U)g_stage3_pose=1U;
 s3_valid=s3_seq=0U;
 g_stage3_vision_quality_present=g_stage3_edge_turn_present=0U;
 g_stage3_vision_xy_spread_um=g_stage3_vision_yaw_spread_mdeg=g_stage3_vision_reason=0U;
 g_stage3_edge_turn_mdeg=0;
}
static void S3_Fail(uint32_t reason)
{
 if(!g_stage3_fault)g_stage3_fault=reason;
 g_stage3_state=9U;s3_valid=0U;
 if(g_stage3_replay_state>=1U && g_stage3_replay_state<=4U)g_stage3_replay_state=9U;
 /* Replace even unconsumed owner requests before the backend service runs. */
 if(SourceBodyStep_Busy() || g_source_body_step_request)g_source_body_step_request=9U;
 if(g_it_state==1U || g_it_request)g_it_request=9U;
}
uint32_t Stage3_ReplayBodyQueueOwned(void)
{
 return Stage3_Owns() && g_stage3_replay_state==2U && g_stage3_replay_run==g_stage3_run;
}
uint32_t Stage3_ReplayStopPending(void)
{
 extern volatile uint32_t g_vehicle_key;
 if(Stage3_ReplayBodyQueueOwned())
  return g_stage3_request==9U || g_source_body_step_request==9U ||
   g_it_request==9U || g_vehicle_key || !GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_13);
 /* Stage3 can mark a fault before the CAN task consumes the SBS STOP. */
 return Stage3_Owns() && g_stage3_replay_state==9U &&
  g_stage3_replay_run==g_stage3_run && g_source_body_step_request==9U;
}
uint32_t Stage3_FastTransferStopPending(void)
{
 extern volatile uint32_t g_vehicle_key;
 return !Stage3_Owns() || g_stage3_state!=5U || g_stage3_fault ||
     g_stage3_request==9U || g_it_request==9U ||
     g_vehicle_key || !GPIO_ReadInputDataBit(GPIOC,GPIO_Pin_13);
}
void Stage3_KeyEvent(void)
{
#if VEHICLE_STAGE3_STANDALONE_ENABLE
 if(g_stage3_state==9U || g_stage3_request==9U)return;
 g_stage3_request=(g_stage3_state==0U || g_stage3_state==6U)?1U:9U;
#else
 if(g_stage3_state==0U)g_stage3_request=10U;
 else if(g_stage3_state==11U)g_stage3_request=1U;
 else if(g_stage3_state==7U){
  if(g_it_request==18U || (g_it_action==18U && g_it_state==1U))g_stage3_request=9U;
  else g_stage3_request=2U;
 }
 else if(g_stage3_state!=6U && g_stage3_state!=9U)g_stage3_request=9U;
#endif
}
void Stage3_Arrive(void){g_stage3_request=1U;}
uint32_t Stage3_BindMission(const Stage3_Task *task,const uint32_t slots[3])
{
 uint32_t i,j,found;
 if(!task || !slots || !task->run_id || task->batch_id<1U || task->batch_id>2U ||
    (g_stage3_state!=0U && g_stage3_state!=6U && g_stage3_state!=7U && g_stage3_state!=11U) ||
    g_it_state==1U || g_it_request || g_stage3_request || s3_pending || s3_teach_pending)return 0U;
 for(i=0U;i<3U;i++){
  if(task->colors[i]<1U || task->colors[i]>6U || task->positions[i]<1U || task->positions[i]>3U || slots[i]<1U || slots[i]>6U)return 0U;
  for(j=0U;j<i;j++)if(task->colors[i]==task->colors[j] || task->positions[i]==task->positions[j] || slots[i]==slots[j])return 0U;
  found=0U;for(j=0U;j<3U;j++)if(slots[j]==task->colors[i])found++;
  if(found!=1U)return 0U;
 }
 for(i=0U;i<3U;i++){g_stage3_colors[i]=task->colors[i];g_stage3_positions[i]=task->positions[i];g_stage3_slot_colors[i]=slots[i];}
 g_stage3_task_run=task->run_id;g_stage3_task_batch=task->batch_id;return 1U;
}
static uint32_t S3_Platform(void)
{return g_safety_ready && g_can_test_result==1U && !g_safety_fault && !g_rtos_fault &&
 !g_can_ctrl_fault_latched && !Low_Busy() && !SourceBodyStep_Busy() && g_it_state!=1U && g_it_state!=9U;}
static void S3_ReadActual(void)
{
 g_stage3_actual_yaw=g_dm_can2_logical_position_deg;
 g_stage3_actual_x=STARTUP_EXTENSION_EXTEND_SIGN*(g_startup_extension_current_deg-g_extension_home_reference_deg)*
  (3200.0f/360.0f)/VEHICLE_EXTENSION_PULSES_PER_MM;
 if(g_lift_ruler_controller.top_scale){
  g_stage3_actual_depth=(g_vehicle_lift_current_deg-
   (float)g_lift_ruler_controller.top_position_raw/(float)g_lift_ruler_controller.top_scale)*(3200.0f/360.0f);
  g_stage3_actual_z_mm=g_stage3_actual_depth/SOURCE_LIFT_PULSES_PER_MM;
 }
}
static uint32_t S3_TargetPosition(uint32_t item)
{
 uint32_t i;
 if(g_stage3_cycle_mode!=2U || s3_module_run)return g_stage3_positions[item];
 if(!g_stage3_first_mapping_valid)return 0U;
 for(i=0U;i<3U;i++)if(g_stage3_first_colors[i]==g_stage3_colors[item])
  return g_stage3_first_positions[i];
 return 0U;
}
/* Storage presets are independent of rough and manual teaching targets. */
#if VEHICLE_STAGE3_PROFILE_PRESET_ENABLE
static const float s3_storage_yaw[3]=VEHICLE_STAGE3_STORAGE_RING_YAW_DEG;
static const float s3_storage_depth[3]=VEHICLE_STAGE3_STORAGE_PLACE_PULSES;
#endif
static float S3_ObserveYaw(uint32_t storage)
{
#if VEHICLE_STAGE3_PROFILE_PRESET_ENABLE
 if(storage)return VEHICLE_STAGE3_STORAGE_OBSERVE_DEG;
#else
 (void)storage;
#endif
 return g_stage3_observe_yaw;
}
static float S3_RingYaw(uint32_t ring,uint32_t storage)
{
#if VEHICLE_STAGE3_PROFILE_PRESET_ENABLE
 if(storage)return s3_storage_yaw[ring];
#else
 (void)storage;
#endif
 return g_stage3_target_yaw[ring];
}
static float S3_RingDepth(uint32_t ring,uint32_t storage)
{
#if VEHICLE_STAGE3_PROFILE_PRESET_ENABLE
 if(storage)return s3_storage_depth[ring];
#else
 (void)storage;
#endif
 return g_stage3_target_depth[ring];
}
static float S3_PlaceDepth(uint32_t ring,uint32_t mode,uint32_t storage)
{
 return S3_RingDepth(ring,storage)-
  (mode==2U?VEHICLE_STAGE3_STACK_HEIGHT_MM*SOURCE_LIFT_PULSES_PER_MM:0.0f);
}
static float S3_CarrierPickDepth(void)
{
 return g_stage3_pick_depth+
  (g_stage3_task_run?(g_stage3_cycle_mode==1U ? 1.5f-5.0f : 1.5f)*SOURCE_LIFT_PULSES_PER_MM:0.0f);
}
static uint32_t S3_Config(void)
{
 uint32_t i,j,found,first=g_stage3_test_first_item,count=g_stage3_test_count;
 const uint32_t storage=s3_module_run && g_stage3_cycle_mode!=1U;
 if(g_stage3_cycle_mode>2U)return 0U;
 if(g_stage3_task_run && (first!=0U || count!=3U ||
    g_stage3_task_batch<1U || g_stage3_task_batch>2U))return 0U;
 if(first>=3U || count<1U || first+count>3U ||
    !(S3_CarrierPickDepth()>=3200.0f &&
      S3_CarrierPickDepth()<=(float)SPF_STAGE3_MAX_LIFT_PULSES) ||
    !(g_stage3_carrier_yaw>=0.0f && g_stage3_carrier_yaw<=270.0f))return 0U;
 for(i=0U;i<3U;i++){
  if(g_stage3_colors[i]<1U || g_stage3_colors[i]>6U || g_stage3_positions[i]<1U || g_stage3_positions[i]>3U)return 0U;
  for(j=0U;j<i;j++)if(g_stage3_colors[j]==g_stage3_colors[i] || g_stage3_positions[j]==g_stage3_positions[i])return 0U;
  if(g_stage3_cycle_mode==2U){
   uint32_t mapped=S3_TargetPosition(i);
   if(mapped<1U || mapped>3U)return 0U;
   for(j=0U;j<i;j++)if(S3_TargetPosition(j)==mapped)return 0U;
  }
  found=0U;for(j=0U;j<3U;j++)if(g_stage3_slot_colors[j]==g_stage3_colors[i])found++;
  if(found!=1U)return 0U;
 }
 for(i=first;i<first+count;i++){
  j=S3_TargetPosition(i);
  if(j<1U || j>3U)return 0U;
  j--;
  if(g_stage3_cycle_mode==1U && !(g_stage3_recovery_depth[j]>=3200.0f &&
    g_stage3_recovery_depth[j]<=(float)SPF_STAGE3_MAX_LIFT_PULSES))return 0U;
  const float depth=S3_PlaceDepth(j,g_stage3_cycle_mode,storage);
  const float ring_depth=S3_RingDepth(j,storage),yaw=S3_RingYaw(j,storage);
  if(!(depth>=3200.0f && depth<=(float)SPF_STAGE3_MAX_LIFT_PULSES) ||
     !(yaw>=0.0f && yaw<=270.0f) ||
     !(g_stage3_target_x[j]>=0.0f && g_stage3_target_x[j]<=170.0f) ||
     !(ring_depth>=3200.0f && ring_depth<=(float)SPF_STAGE3_MAX_LIFT_PULSES))return 0U;
 }
 return 1U;
}
static uint32_t S3_TeachReady(void)
{
 return (g_stage3_state==0U || g_stage3_state==7U || g_stage3_state==11U) &&
  SingleTeach_ReferencesReady() && g_it_state==2U && !g_it_request &&
  !g_it_cause && !g_it_rejected && !g_stage3_request && !SourceBodyStep_Busy() && !g_source_body_step_request;
}
/* Bench-only ownership, with independent DM and extension readback. */
extern volatile uint32_t g_region_dispatch_test_enable;
volatile uint32_t g_stage3_manual_request,g_stage3_manual_state;
#if VEHICLE_EXTENSION_HOME_ONLY
extern volatile uint32_t g_stage3_manual_x;
#endif
static uint32_t S3_ManualTeach(void)
{
#if VEHICLE_EXTENSION_HOME_ONLY && !APP_MOTOR_OFFLINE_ONLY
 uint32_t request=g_stage3_manual_request;
 g_stage3_manual_request=0U;
 if(!g_stage3_manual_state){
  if((request!=1U && request!=3U) || !g_region_dispatch_test_enable || g_stage3_state!=7U ||
     !S3_TeachReady() || !it_platform() ||
     (request==1U && !it_at_top()) ||
     (request==3U && (g_lift_ruler_state!=LRC_DONE || !g_vehicle_lift_feedback_valid ||
                     !g_lift_ruler_controller.top_valid || !g_lift_ruler_controller.top_scale ||
                     !(g_stage3_actual_depth>=3200.0f && g_stage3_actual_depth<=(float)SPF_STAGE3_MAX_LIFT_PULSES))) ||
     !g_low_wheel_hold_ready ||
     !g_extension_hold_confirmed || !g_dm_posvel_holding || g_dm_can2_motor_state!=1U ||
     g_dm_jog_request || g_stage3_teach_request || s3_teach_pending)return 0U;
  g_stage3_manual_state=1U;
  g_dm_jog_request=3U;
  return 1U;
 }
 if(g_stage3_request==9U || g_it_request==9U || !it_platform() || g_stage3_fault ||
    g_startup_axes_cause || g_dm_jog_first_fault || g_stage3_manual_x==4U){
  if(g_stage3_manual_x==3U)g_stage3_manual_x=2U;
  if(g_stage3_manual_state==6U && g_lift_ruler_state!=LRC_DONE &&
     !g_lift_ruler_stop_pending)g_lift_ruler_request=2U;
  if(g_stage3_manual_state==4U && g_startup_axes_state>=1U && g_startup_axes_state<=3U)
   StartupAxes_Cancel();
  g_stage3_manual_state=5U;
  /* Pass STOP to the existing owner. Other requests remain inhibited. */
  return (g_stage3_request!=9U && g_it_request!=9U);
 }
 if(g_stage3_manual_state==1U){
  if(g_dm_jog_stop_result==2U)g_stage3_manual_state=5U;
  else if(g_dm_jog_state==8U && g_dm_jog_result==2U && g_dm_jog_stop_result==1U &&
          !g_dm_posvel_holding && g_dm_can2_motor_state==0U){
   g_stage3_manual_x=1U;
   g_stage3_manual_state=2U;
  }
 }else if(g_stage3_manual_state==2U && g_stage3_manual_x==2U){
  g_stage3_manual_state=3U;
 }else if(g_stage3_manual_state==3U && request==2U){
  if(it_at_top()){
   g_stage3_manual_state=4U;g_stage3_manual_x=3U;
  }else{
   /* Only the existing powered lift-return operation may run during exit. */
   g_stage3_manual_state=6U;
   g_it_request=4U;return 0U;
  }
 }else if(g_stage3_manual_state==6U){
  if(g_it_state==9U || g_it_cause || g_it_rejected || g_lift_ruler_cause){
   g_stage3_manual_state=5U;return 1U;
  }
  if(g_it_state==2U && g_it_action==4U && !g_it_request && it_at_top()){
   g_stage3_manual_state=4U;g_stage3_manual_x=3U;
  }else{
   if(g_it_request!=4U)g_it_request=0U;
   g_stage3_request=0U;g_stage3_teach_request=0U;return 0U;
  }
 }else if(g_stage3_manual_state==4U && g_stage3_manual_x==0U &&
          StartupAxes_Holding() && g_extension_home_reference_valid && g_extension_hold_confirmed){
  g_stage3_manual_state=0U;
 }
 return 1U;
#else
 g_stage3_manual_request=0U;
 return 0U;
#endif
}

static void S3_Teach(void)
{
 uint32_t n=g_stage3_teach_request,needs_dm,index;g_stage3_teach_request=0U;
 if(s3_teach_pending && !S3_TeachReady()){
  s3_teach_pending=0U;g_stage3_teach_result=3U;g_stage3_teach_missing=1U;
 }
 if(n && !s3_teach_pending){
  g_stage3_teach_result=3U;g_stage3_teach_missing=0U;
  g_stage3_teach_z_source=g_stage3_teach_dm_source=0U;
  if(n>7U || !S3_TeachReady()){g_stage3_teach_missing=1U;return;}
  if(n!=5U && n<6U && (!g_vehicle_lift_feedback_valid || !g_lift_ruler_controller.top_scale)){
   g_stage3_teach_missing=2U;return;
  }
  if((n==2U || n==4U || n==6U || n==7U) && !(g_stage3_teach_measured_x>=0.0f && g_stage3_teach_measured_x<=170.0f)){
   g_stage3_teach_missing=4U;return;
  }
  /* Existing IT completion forwards actual VSP/LRC samples. Never use target Z. */
  s3_teach_z=g_stage3_actual_depth;s3_teach_x=g_stage3_teach_measured_x;
  s3_teach_pending=n;g_stage3_teach_result=2U;
  if(++g_stage3_teach_sequence==0U)g_stage3_teach_sequence=1U;
  if(n==2U || n==4U || n==6U || n==7U)g_stage3_teach_measured_x=-1.0f;
  if(n==2U || n==4U || n==5U || n==6U || n==7U){
   s3_teach_dm_cycle=g_dm_can2_read_cycle;s3_teach_dm_tick=g_dm_can2_feedback_tick;
   s3_teach_holding=g_dm_posvel_holding?1U:0U;
   /* Holding already owns and polls CAN2. Never run generic read beside it. */
   if(!s3_teach_holding)g_dm_can2_read_request=2U;
  }
 }
 if(!s3_teach_pending)return;
 n=s3_teach_pending;needs_dm=(n==2U || n==4U || n==5U || n==6U || n==7U);
 if(needs_dm){
  g_stage3_teach_missing=8U;
  if(s3_teach_holding){
   if(!g_dm_posvel_holding){s3_teach_pending=0U;g_stage3_teach_result=3U;return;}
   if(g_dm_can2_feedback_tick==s3_teach_dm_tick || !it_dm_fresh())return;
   g_stage3_teach_dm_source=1U;
  }else{
   if(g_dm_can2_read_cycle==s3_teach_dm_cycle)return;
   if(g_dm_can2_state==5U){s3_teach_pending=0U;g_stage3_teach_result=3U;return;}
   if(g_dm_can2_state!=4U || !it_dm_fresh())return;
   g_stage3_teach_dm_source=2U;
  }
 }
 if(n==1U)g_stage3_pick_depth=s3_teach_z;
 else if(n>=2U && n<=4U){
  if(n!=3U){g_stage3_target_yaw[n-2U]=g_stage3_actual_yaw;g_stage3_target_x[n-2U]=s3_teach_x;}
  g_stage3_target_depth[n-2U]=s3_teach_z;
 }else if(n==6U || n==7U){
  index=n==6U?0U:2U;g_stage3_target_yaw[index]=g_stage3_actual_yaw;g_stage3_target_x[index]=s3_teach_x;
 }else g_stage3_carrier_yaw=g_stage3_actual_yaw;
 if(n!=5U && n<6U)g_stage3_teach_z_source=1U;
 s3_teach_pending=0U;g_stage3_teach_missing=0U;g_stage3_teach_saved_sequence=g_stage3_teach_sequence;g_stage3_teach_result=1U;
}
static void S3_LockConfig(void)
{
 uint32_t i;
 s3_first=g_stage3_test_first_item;s3_count=g_stage3_test_count;
 s3_pick=S3_CarrierPickDepth();s3_carrier=s3_module_run ? VEHICLE_CARRIER_ARM_DEG : g_stage3_carrier_yaw;
 s3_round_trip=g_stage3_task_run!=0U;
 s3_cycle_mode=g_stage3_cycle_mode;s3_low_handoff=s3_storage_exit_done=s3_returned_to_tray=0U;
 const uint32_t storage=s3_module_run && s3_cycle_mode!=1U;
 s3_slot_lower_sequence=s3_slot_lower_item=0U;s3_slot_release_base=0.0f;
 if(s3_cycle_mode==1U){
  if(!g_lift_ruler_controller.top_scale){S3_Fail(12U);return;}
  s3_slot_release_base=S3_SafeTopPulses();
  if(!(s3_slot_release_base>=0.0f &&
       s3_slot_release_base+(float)SPF_CARRIER_EXTRA_DOWN_PULSES<=SPF_STAGE3_MAX_LIFT_PULSES)){
   S3_Fail(12U);return;
  }
 }
 g_stage3_locked_run=g_stage3_run;
 s3_locked_top_raw=g_lift_ruler_controller.top_position_raw;
 s3_locked_top_scale=g_lift_ruler_controller.top_scale;
 s3_locked_extension_home=g_extension_home_reference_deg;
 g_stage3_placed_count=g_stage3_recovered_count=0U;
 for(i=0U;i<3U;i++){
  s3_colors[i]=g_stage3_colors[i];s3_positions[i]=S3_TargetPosition(i);s3_slots[i]=g_stage3_slot_colors[i];
  s3_yaw[i]=S3_RingYaw(i,storage);s3_x[i]=g_stage3_target_x[i];
  s3_depth[i]=S3_PlaceDepth(i,s3_cycle_mode,storage);
  s3_recovery_depth[i]=g_stage3_recovery_depth[i];
 }
 g_stage3_item=s3_first;g_stage3_phase=0U;g_stage3_state=5U;
#if APP_ZONE2_MISSION_ENABLE
 if(s3_module_run)Pixel_Record(s3_module_run,PX_ARM,(uint32_t)xTaskGetTickCount());
#endif
}
static void S3_Command(uint32_t action)
{g_it_carrier_auto_deg=-1.0f;g_it_request=action;s3_pending=action;}
static uint32_t S3_Complete(void)
{
 if(!s3_pending)return 1U;
 if(g_it_rejected){S3_Fail(g_it_rejected);return 0U;}
 if(g_it_request || g_it_state!=2U || g_it_action!=s3_pending)return 0U;
 s3_pending=0U;return 1U;
}
#if APP_ZONE2_MISSION_ENABLE
static uint32_t S3_MapConfirm(AppZone2Action action)
{
 uint8_t item=(uint8_t)g_stage3_item;
 /* Keep mechanical action receipts independent of camera occupancy. */
 if(!s3_module_run)return 1U;
 if(item>=3U)return 0U;
 if(AppZone2_StationConfirm(s3_module_run,item,action,(uint8_t)s3_colors[item],
                           (uint8_t)s3_positions[item]))return 1U;
 S3_Fail(12U);
 return 0U;
}
#endif
static void S3_Axis(uint32_t axis,float value)
{
 g_it_axes=axis;
 if(axis==SPF_DM)g_it_dm_deg=value;
 else if(axis==SPF_EXT)g_it_extension_mm=value;
 else g_it_lift_pulses=value;
 S3_Command(3U);
}
/* Scoped permission for the dedicated Stage3 two-stepper transfer. */
static uint32_t S3_TrayGripElapsed(void)
{return s3_tray_grip_sent && (uint32_t)((uint32_t)xTaskGetTickCount()-s3_tray_grip_tick)>=100U;}
static uint32_t S3_AnticipatoryOwned(uint32_t phase)
{
 return Stage3_Owns() && s3_round_trip &&
  (s3_cycle_mode==1U ||
   (s3_module_run && (s3_cycle_mode==0U || s3_cycle_mode==2U) &&
    (phase==0U || phase==4U || phase==5U || phase==6U || phase==7U || phase==11U))) &&
  g_stage3_state==5U && g_stage3_phase==phase && g_stage3_locked_run==g_stage3_run &&
  !g_stage3_fault && g_low_wheel_hold_ready;
}
#if !APP_MOTOR_OFFLINE_ONLY
static uint32_t S3_StationTrayPickupOwned(void)
{
 return s3_module_run && s3_pending==3U && S3_AnticipatoryOwned(5U);
}
static uint32_t S3_StationWorkOwned(void)
{
 return s3_module_run && Stage3_PositionChainActive() && g_stage3_locked_run==g_stage3_run &&
  g_low_wheel_hold_ready;
}
#endif
uint32_t Stage3_CarrierReturn600Owned(void)
{
 return S3_AnticipatoryOwned(27U) && s3_pending==4U &&
  g_it_state==1U && g_it_action==4U;
}
static uint32_t S3_FastRecoveryOwned(void)
{
 return Stage3_Owns() && s3_round_trip && s3_cycle_mode==1U && g_stage3_state==5U &&
  g_stage3_phase==21U && s3_pending==3U && !g_stage3_fault && g_low_wheel_hold_ready;
}
static uint32_t S3_FirstRecoveryTransfer(uint32_t phase)
{
 return s3_module_run && Stage3_Owns() && s3_round_trip && s3_cycle_mode==1U &&
  g_stage3_state==5U && g_stage3_phase==phase && s3_count==3U && s3_first==0U &&
  g_stage3_locked_run==g_stage3_run && g_low_wheel_hold_ready && !g_stage3_fault &&
  s3_positions[s3_first]!=3U && /* Keep ring 3 X/Z pickup. */
  (phase==S3_SYNC_RETURN_PHASE?
   g_stage3_item==2U && g_stage3_placed_count==2U:
   g_stage3_item==0U && g_stage3_placed_count==3U && !g_stage3_recovered_count);
}
static uint32_t S3_FirstRecoveryXYOwned(void)
{
 uint32_t ring;
 if(!S3_FirstRecoveryTransfer(S3_RECOVER_FIRST_PHASE) || s3_pending!=3U ||
    Stage3_FastTransferStopPending() || !it_at_top())return 0U;
 ring=s3_positions[s3_first]-1U;
 return ring<3U && g_it_dm_deg==s3_yaw[ring] && g_it_extension_mm==s3_x[ring];
}
#if !APP_MOTOR_OFFLINE_ONLY
static uint32_t S3_ExtensionStoppedAtHome(void)
{
 if(VehicleSourceParallel_Owns() || !VSP_Query(6U,0x1a,4U) || (s_rx.Data[2]&3U))return 0U;
 vsp_axis[0].options=s_rx.Data[2];
 return VSP_Position(6U,&vsp_axis[0]) &&
  fabsf(vsp_axis[0].current-g_extension_home_reference_deg)<=SOURCE_EXTENSION_ZERO_DONE_DEG &&
  VSP_Query(6U,0x3a,3U) && (s_rx.Data[1]&0x0dU)==1U;
}
#endif
/* Third placement to first recovery: lift clear before releasing yaw and X. */
static uint32_t S3_EmptyHandoffOwned(void)
{
 return Stage3_Owns() && s3_round_trip && s3_cycle_mode==1U && s3_low_handoff==1U &&
  g_stage3_state==5U && g_stage3_phase==S3_SYNC_RETURN_PHASE &&
  g_stage3_item+1U==s3_first+s3_count && g_stage3_locked_run==g_stage3_run &&
  s3_pending==3U && !g_stage3_fault && g_low_wheel_hold_ready;
}
static uint32_t S3_HandoffYawReady(uint32_t ring)
{
 return ring<3U && it_dm_fresh() &&
  (Stage3_PositionChainActive()?g_dm_can2_motor_state==1U:g_dm_posvel_holding) &&
  fabsf(g_dm_can2_logical_position_deg-s3_yaw[ring])<=3.0f;
}
static uint32_t S3_LowHandoffOwned(void)
{
 uint32_t ring=s3_positions[s3_first]-1U;
 return Stage3_Owns() && s3_round_trip && s3_cycle_mode==1U && s3_low_handoff==2U &&
  g_stage3_locked_run==g_stage3_run && g_stage3_item==s3_first && ring<3U &&
  SingleTeach_ReferencesReady() && g_vehicle_lift_feedback_valid && g_lift_ruler_controller.top_scale &&
  g_stage3_state==5U && (g_stage3_phase==17U || g_stage3_phase==18U) &&
  (g_stage3_phase==17U?g_it_dm_deg==s3_yaw[ring]:g_it_extension_mm==s3_x[ring]) &&
  s3_pending==3U && !g_stage3_fault && g_low_wheel_hold_ready;
}
static float S3_SafeTopPulses(void)
{
 return ((float)(g_lift_ruler_controller.safe_position_raw-g_lift_ruler_controller.top_position_raw)/
  (float)g_lift_ruler_controller.top_scale)*VEHICLE_LIFT_DOWN_SIGN*(3200.0f/360.0f);
}
/* Real fresh DONE of this exact carrier-lowering command is the release permit. */
static uint32_t S3_CarrierLowerConfirmed(void)
{
#if APP_MOTOR_OFFLINE_ONLY
 return 0U;
#else
 float depth;
 if(!(s3_cycle_mode==1U && it_command.kind==SPF_CMD_STAGE3_LOADED_RETURN &&
  it_command.axes_mask==(SPF_DM|SPF_EXT|SPF_LIFT) &&
  it_command.goal.dm_deg==s3_carrier && it_command.goal.extension_mm==0.0f &&
  it_command.goal.lift_pulses==s3_slot_release_base &&
  !VehicleSourceParallel_Owns() && g_source_parallel_state==3U &&
  g_source_parallel_done_mask==(SPF_DM|SPF_EXT|SPF_LIFT) &&
  vsp_group.command.sequence==it_command.sequence))return 0U;
 /* Z can finish before delayed loaded yaw. Completed axes stop polling;
  * refresh actual Z in this sole CAN owner before release, without a new move. */
 if(!VehicleArm_Stage3LiftDepthFresh(it_command.sequence,&depth)){
  if(!VSP_Position(5U,&vsp_axis[1]) ||
     !VehicleArm_Stage3LiftDepthFresh(it_command.sequence,&depth))return 0U;
 }
 const float error=depth-it_command.goal.lift_pulses;
 const float tolerance=SOURCE_TOP_TOLERANCE_DEG*(3200.0f/360.0f);
 return S3_StationWorkOwned() && VSP_ZDescending(&vsp_axis[1])?
  error>=-tolerance:fabsf(error)<=tolerance;
#endif
}
static uint32_t S3_CarrierReleaseAllowed(void)
{
 return S3_AnticipatoryOwned(26U) && s3_slot_lower_sequence &&
  s3_slot_lower_item==g_stage3_item+1U && s3_slot_lower_sequence==it_command.sequence &&
  S3_CarrierLowerConfirmed();
}
static float S3_TrayPickupYaw(void)
{return s3_carrier;}

/* Storage returns to the carrier between items, then stows after the final item. */
static uint32_t S3_StorageExitScope(void)
{
 uint32_t last=s3_first+s3_count;
 return s3_module_run && Stage3_Owns() && g_stage3_state==5U && g_stage3_phase==S3_SYNC_RETURN_PHASE &&
  (s3_cycle_mode==0U || s3_cycle_mode==2U) && last>=1U && last<=3U &&
  g_stage3_item<last &&
  g_stage3_locked_run==g_stage3_run && !g_stage3_fault && !Stage3_FastTransferStopPending();
}
static uint32_t S3_StorageExitOwned(void)
{return S3_StorageExitScope() && s3_pending==3U;}
static uint32_t S3_SyncPlaceOwned(void)
{
 return Stage3_Owns() && s3_round_trip && g_stage3_state==5U &&
  (g_stage3_phase==S3_SYNC_PLACE_PHASE || g_stage3_phase==S3_SYNC_RETURN_PHASE ||
   (s3_cycle_mode==1U && g_stage3_phase==19U && g_stage3_item<3U &&
    (s3_low_handoff==2U || s3_positions[g_stage3_item]==1U || s3_positions[g_stage3_item]==3U))) && s3_pending==3U &&
  !g_stage3_fault && g_low_wheel_hold_ready;
}
static void S3_IndexItemSlot(void)
{
 uint32_t slot=0U;
 while(slot<3U && s3_slots[slot]!=s3_colors[g_stage3_item])slot++;
 if(slot==3U){S3_Fail(12U);return;}
 g_it_carrier_deg=(float)(slot*120U);
 S3_Command(10U);
}
static uint32_t S3_BeginRecoverPlaced(void)
{
 uint32_t i,j;
 if(g_stage3_state!=6U || g_stage3_fault || g_stage3_placed_count!=3U ||
    g_stage3_recovered_count || !g_stage3_locked_run || g_stage3_locked_run!=g_stage3_run ||
    s3_first!=0U || s3_count!=3U || s3_cycle_mode==2U ||
    !S3_Platform() || !SingleTeach_ReferencesReady() || !g_low_wheel_hold_ready ||
    !it_at_top() || s3_pending || g_it_request || s3_teach_pending ||
    g_stage3_teach_request || g_source_body_step_request ||
    s3_locked_top_raw!=g_lift_ruler_controller.top_position_raw ||
    s3_locked_top_scale!=g_lift_ruler_controller.top_scale ||
    s3_locked_extension_home!=g_extension_home_reference_deg)return 0U;
 for(i=0U;i<3U;i++){
  j=s3_positions[i]-1U;
  if(!(g_stage3_recovery_depth[j]>=3200.0f &&
    g_stage3_recovery_depth[j]<=(float)SPF_STAGE3_MAX_LIFT_PULSES))return 0U;
 }
 for(i=0U;i<3U;i++)s3_recovery_depth[i]=g_stage3_recovery_depth[i];
 s3_cycle_mode=1U;s3_round_trip=1U;s3_tray_valid=0U;s3_low_handoff=0U;
 g_stage3_fast_timing_mask=0U;
 g_stage3_item=s3_first;g_stage3_phase=S3_RECOVER_FIRST_PHASE;g_stage3_state=5U;
 S3_Pose();return 1U;
}
#if APP_ZONE2_MISSION_ENABLE
#include "v9_speed.inc"
#endif
static void Stage3_Line(uint32_t now)
{
 uint32_t fields[14],crc=0U,i,n,count,age,valid,seq;
 if(s3_used && s3_input[s3_used-1U]=='\r')s3_used--;
 s3_input[s3_used]='\0';
#if APP_ZONE2_MISSION_ENABLE
 if(s3_module_run){
  if(!strncmp(s3_input,"O92,",4)||!strncmp(s3_input,"OX1,",4)||!strncmp(s3_input,"OX2,",4))V9_Line(now);
  return;
 }
#endif
 if(s3_used<=8U || strncmp(s3_input,"O31,",4U)){g_stage3_rx_bad++;return;}
 n=s3_used-4U;
 count=SC_ReadFields(s3_input+4,s3_input+n,
  (1UL<<4)|(1UL<<5)|(1UL<<6)|(1UL<<8)|(1UL<<13),fields,14U);
 if(count!=10U && count!=13U && count!=14U){g_stage3_rx_bad++;return;}
 for(i=0U;i<4U;i++){
  char h=s3_input[n+i];uint32_t v;
  if(h>='0' && h<='9')v=(uint32_t)(h-'0');
  else if(h>='A' && h<='F')v=(uint32_t)(h-'A'+10);
  else {g_stage3_rx_bad++;return;}crc=(crc<<4)|v;
 }
 seq=fields[2];valid=fields[3];age=fields[9];
 if(crc!=SC_Crc(s3_input,n) || valid>2U || (valid==2U && !s3_module_run) || !seq ||
    (count==14U && ((int32_t)fields[13]<-90000 || (int32_t)fields[13]>90000))){
  g_stage3_rx_bad++;return;
 }
 if(g_stage3_state!=2U || fields[0]!=g_stage3_run || fields[1]!=g_stage3_pose ||
    age>0x7fffffffUL || (s3_seq && (int32_t)(seq-s3_seq)<=0))return;
 g_stage3_vision_quality_present=count>=13U;
 g_stage3_vision_xy_spread_um=count>=13U?fields[10]:0U;
 g_stage3_vision_yaw_spread_mdeg=count>=13U?fields[11]:0U;
 g_stage3_vision_reason=count>=13U?fields[12]:0U;
 g_stage3_edge_turn_present=count==14U;
 g_stage3_edge_turn_mdeg=count==14U?(int32_t)fields[13]:0;
 if(count>=13U && (fields[12] ||
    (valid==1U && g_stage3_cycle_mode!=2U && fields[10]>S3_STATIC_XY_SPREAD_UM)))valid=0U;
 s3_seq=seq;s3_rx_tick=now;s3_age=age;s3_valid=valid;
 g_stage3_right_um=(int32_t)fields[4];g_stage3_forward_um=(int32_t)fields[5];
 g_stage3_yaw_mdeg=(int32_t)fields[6];g_stage3_rx++;
 g_stage3_error_norm_um=fields[7];g_stage3_error_yaw_mdeg=(int32_t)fields[8];
}
static uint32_t Stage3_SharedByte(uint8_t b,uint32_t now,uint32_t binary_active)
{
 if(s3_active && (uint32_t)(now-s3_last_byte)>=200U)s3_active=s3_used=0U;
 if(!s3_active){if(binary_active || b!='O')return 0U;s3_active=1U;s3_used=0U;}
 s3_last_byte=now;
 if(b=='\n'){Stage3_Line(now);s3_active=s3_used=0U;return 1U;}
 if((b<32U && b!='\r') || s3_used>=sizeof(s3_input)-1U){s3_active=s3_used=0U;g_stage3_rx_bad++;return 1U;}
 s3_input[s3_used++]=(char)b;return 1U;
}
static void Stage3_Telemetry(uint32_t now)
{
 char wire[192];int n;
 const uint32_t preparing=s3_module_run && g_stage3_request==1U;
 const uint32_t run=preparing?s3_module_run:g_stage3_run;
 const uint32_t item=preparing?0U:g_stage3_item;
 if((uint32_t)(now-s3_tx_tick)<100U)return;
 n=snprintf(wire,sizeof(wire),"S31,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,",
  (unsigned long)run,(unsigned long)(preparing?1U:g_stage3_state),(unsigned long)g_stage3_pose,(unsigned long)item,
  (unsigned long)g_stage3_colors[0],(unsigned long)g_stage3_colors[1],(unsigned long)g_stage3_colors[2],
  (unsigned long)(preparing?0U:g_stage3_align_done),(unsigned long)(preparing?0U:g_stage3_config_ready));
 if(n<=0 || (uint32_t)n>=sizeof(wire)-7U)return;
 snprintf(wire+n,sizeof(wire)-(uint32_t)n,"%04X\r\n",SC_Crc(wire,(uint32_t)n));
#if APP_ZONE2_MISSION_ENABLE
 if(s3_module_run){
  if(RegionPlacement_Send(wire,(uint16_t)((uint32_t)n+6U),run,g_stage3_pose,item,now)){
   s3_tx_tick=now;g_stage3_tx++;
  }
  return;
 }
#endif
 if(USART6_VisionSend((const uint8_t*)wire,(uint16_t)((uint32_t)n+6U))){s3_tx_tick=now;g_stage3_tx++;}
}

static uint32_t S3_ReplayNext(uint32_t value)
{return value==UINT32_MAX?1U:value+1U;}

static void S3_ReplayBegin(void)
{
 g_stage3_replay_step=0U;g_stage3_replay_state=0U;
 if(g_stage3_replay_enable==1U && g_region_dispatch_test_enable){
  g_stage3_replay_run=g_stage3_run;g_stage3_replay_state=1U;
 }
 g_stage3_replay_enable=0U;
}

static void S3_ReplayService(void)
{
 static const uint8_t direction[]={0U,0U,0U,2U,0U,2U,2U,0U,2U};
 static const uint8_t distance[]={2U,5U,2U,2U,1U,1U,1U,1U,1U};
 uint32_t step=g_stage3_replay_step;
 if(g_stage3_replay_run!=g_stage3_run || g_source_body_step_reason ||
    g_source_align_rejected!=s3_replay_rejected){S3_Fail(12U);return;}
 if(g_stage3_replay_state==2U){
  if(g_source_body_step_request)return;
  if(s3_replay_expected){
   uint32_t seq=g_source_align_command_seq;
   if(seq==s3_replay_previous)return;
   if(seq!=s3_replay_expected){S3_Fail(12U);return;}
   if(g_source_body_step_state!=3U || g_chassis_auto_active ||
      !g_source_body_step_session || g_source_body_step_session==s3_replay_session)return;
   g_stage3_replay_step=++step;s3_replay_expected=0U;
  }
  if(SourceBodyStep_Busy() || g_chassis_auto_active || g_chassis_auto_request)return;
  if(step==sizeof(distance)){
   if(!g_source_align_chain_active){S3_Fail(12U);return;}
   g_stage3_replay_state=3U;g_stage3_state=4U;
   g_source_body_step_request=7U;return;
  }
  if(step>sizeof(distance) || g_it_request || g_it_state!=2U){S3_Fail(12U);return;}
  s3_replay_session=g_source_body_step_session;
  s3_replay_previous=g_source_align_command_seq;
  s3_replay_expected=S3_ReplayNext(s3_replay_previous);
  g_source_align_direction=direction[step];g_source_align_distance_mm=(float)distance[step];
  g_stage3_body_steps++;g_source_body_step_request=2U;return;
 }
 if(g_source_body_step_request || SourceBodyStep_WheelWindow() ||
    g_chassis_auto_active || g_chassis_auto_request)return;
 if(g_low_wheel_hold_stage==99U){S3_Fail(12U);return;}
 if(!g_low_wheel_hold_ready || g_low_wheel_hold_stage!=13U ||
    g_low_wheel_hold_cycle==s3_replay_lock_cycle){
  if(g_stage3_replay_state==4U){S3_Fail(12U);return;}
  if(!g_low_wheel_hold_request && !g_low_wheel_hold_stage)g_low_wheel_hold_request=1U;
  return;
 }
 if(Buzzer_IsBusy())return;
 if(g_stage3_replay_state==3U){
  Buzzer_StartTimed(2U,80U,80U);g_stage3_replay_state=4U;return;
 }
 g_stage3_fast_align_tick=(uint32_t)xTaskGetTickCount();g_stage3_fast_timing_mask|=1U;
 g_stage3_align_done=1U;g_stage3_state=7U;g_stage3_replay_state=5U;S3_Pose();
 if(g_stage3_task_run==g_stage3_run && g_stage3_config_ready)S3_LockConfig();
}

static uint32_t S3_PrefetchNextTray(uint32_t item)
{
 uint32_t slot=0U;
 if(item>=s3_first+s3_count)return 1U;
 if(s3_tray_valid && g_stage3_tray_prefetch_item==item)return 1U;
 while(slot<3U && s3_slots[slot]!=s3_colors[item])slot++;
 if(slot>=3U || CarrierPwm_Write(500U+(slot*120U*2000U+135U)/270U)!=1U){S3_Fail(9U);return 0U;}
 s3_tray_valid=1U;
 g_stage3_tray_prefetch_item=item;g_stage3_tray_prefetch_writes++;
 return 1U;
}
static void Stage3_Service(uint32_t now)
{
 uint32_t request=g_stage3_request;g_stage3_request=0U;
 S3_ReadActual();
 if(request==9U)s3_start_retry=0U;
 if(s3_start_retry){
  if((int32_t)(now-s3_start_retry_tick)>=S3_START_RETRY_MS){s3_start_retry=0U;g_stage3_rejected++;request=0U;}
  else request=1U;
 }
 if(request){
  if(s3_teach_pending || g_stage3_teach_request){g_stage3_teach_result=3U;g_stage3_teach_missing=1U;}
  s3_teach_pending=0U;g_stage3_teach_request=0U;
 }else S3_Teach();
 g_stage3_config_ready=S3_Config();
 if(request==9U && g_stage3_state && g_stage3_state!=6U && g_stage3_state!=9U){S3_Fail(2U);return;}
 if(request==10U || request==1U){
#if VEHICLE_STAGE3_STANDALONE_ENABLE
  if(request==1U && !g_stage3_config_ready){
   if(!s3_start_retry){s3_start_retry=1U;s3_start_retry_tick=now;return;}
   return;
  }
#endif
  if((request==10U && g_stage3_state!=0U) || (request==1U && g_stage3_state!=0U && g_stage3_state!=11U && g_stage3_state!=6U) ||
     !S3_Platform() || SourceBodyStep_WheelWindow() || g_it_request){
   if(request==1U){if(!s3_start_retry){s3_start_retry=1U;s3_start_retry_tick=now;return;}return;}
   g_stage3_rejected++;return;
  }
  if(request==1U)s3_start_retry=0U;
  if(++g_stage3_run==0U)g_stage3_run=1U;
  if(request==1U)S3_ReplayBegin();
  g_stage3_state=request==10U?10U:1U;g_stage3_phase=0U;g_stage3_item=0U;g_stage3_timeout_release=g_stage3_align_done=0U;
  s3_pending=s3_loader_slot=s3_loader_dwell=0U;
  s3_tray_valid=g_stage3_tray_prefetch_writes=0U;
  if((g_stage3_cycle_mode==1U || g_stage3_cycle_mode==0U || g_stage3_cycle_mode==2U) &&
     s3_departure_tray_ticket &&
     s3_departure_tray_ticket==g_stage3_task_run &&
     s3_departure_tray_batch==g_stage3_task_batch && s3_departure_tray_slot<3U &&
     s3_departure_tray_color==g_stage3_colors[0] &&
     g_stage3_slot_colors[s3_departure_tray_slot]==s3_departure_tray_color){
   s3_tray_valid=1U;g_stage3_tray_prefetch_item=0U;
  }
  s3_departure_tray_ticket=0U;
  g_stage3_fast_timing_mask=g_stage3_fast_align_tick=g_stage3_fast_place_tick=g_stage3_fast_recover_tick=0U;
  g_low_wheel_hold_ready=g_low_wheel_hold_stage=g_low_wheel_hold_request=0U;S3_Pose();
 }
 if(request==32U){
  if(!S3_BeginRecoverPlaced())g_stage3_rejected++;
  return;
 }
 if(!g_stage3_state || g_stage3_state==6U || g_stage3_state==9U || g_stage3_state==11U)return;
 if(g_safety_fault || g_rtos_fault || g_can_ctrl_fault_latched || g_it_state==9U || g_low_state==9U ||
    g_startup_axes_cause || g_lift_ruler_cause || g_dm_jog_first_fault || g_source_body_step_reason || g_source_body_step_state==9U){
  S3_Fail(g_it_cause?g_it_cause:12U);return;
 }
 if(g_stage3_replay_state>=2U && g_stage3_replay_state<=4U){
  if(g_it_request==9U){S3_Fail(2U);return;}
  S3_ReplayService();return;
 }
 if(g_stage3_replay_state==5U && request &&
    !(request==2U && g_stage3_state==7U && g_stage3_task_run && g_stage3_config_ready)){
  /* A replay is bench-only: no automatic state-5 path may open the jaw. */
  g_stage3_rejected++;return;
 }
 /* Explicit bench re-observation; clears only the previous visual result.
  * Configured placement cannot start through this bench-only path. */
 if(request==31U){
  if(!g_region_dispatch_test_enable || g_stage3_state!=7U || g_stage3_config_ready ||
     g_stage3_manual_state || !S3_TeachReady() || !S3_Platform() ||
     s3_pending || !it_at_top() || !g_low_wheel_hold_ready ||
     !g_extension_home_reference_valid || !g_extension_hold_confirmed ||
     !g_dm_posvel_holding || g_dm_can2_motor_state!=1U ||
     !(g_stage3_observe_yaw>=0.0f && g_stage3_observe_yaw<=270.0f)){
   g_stage3_rejected++;return;
  }
  g_stage3_timeout_release=g_stage3_align_done=0U;
  g_low_wheel_hold_ready=g_low_wheel_hold_stage=g_low_wheel_hold_request=0U;
  g_stage3_phase=0U;g_stage3_state=1U;S3_Pose();return;
 }
 /* Explicit one-step calibration, using the same SBS executor and epoch fence.
  * Host sets its direction/distance or signed turn first; never writes state. */
 if(g_stage3_replay_state==1U && (request==20U || request==21U || request==30U)){
  g_stage3_rejected++;return;
 }
 if(request==30U){
  if(g_stage3_state!=2U || !S3_Platform() || s3_pending || g_it_request ||
     SourceBodyStep_Busy() || g_source_body_step_request){g_stage3_rejected++;return;}
  /* Explicit manual calibration is not a successful visual alignment. */
  g_stage3_timeout_release=g_stage3_align_done=0U;S3_Pose();
  g_low_wheel_hold_ready=g_low_wheel_hold_stage=g_low_wheel_hold_request=0U;
  g_stage3_state=4U;
  if(g_source_align_chain_active)g_source_body_step_request=7U;
  return;
 }
 if((request==20U || request==21U) && g_stage3_state==2U){
  if(SourceBodyStep_Busy() || g_source_body_step_request || g_it_request || g_it_state!=2U){g_stage3_rejected++;return;}
  s3_step_seq=g_source_align_command_seq;S3_Pose();g_stage3_state=3U;g_stage3_body_steps++;
  g_source_body_step_request=request==20U?2U:3U;return;
 }
 if(g_stage3_state==10U){
  if(s3_pending){
   if(!S3_Complete())return;
   if(s3_loader_slot==2U){g_stage3_state=11U;S3_Pose();return;}
   s3_wait_tick=now;s3_loader_dwell=1U;return;
  }
  if(s3_loader_dwell){if((uint32_t)(now-s3_wait_tick)<2000U)return;s3_loader_dwell=0U;s3_loader_slot++;}
  g_it_carrier_deg=(float)(s3_loader_slot*120U);S3_Command(10U);return;
 }
 if(g_stage3_state==1U){
  static const uint32_t prep[]={1U,2U,7U,6U,3U,3U};
  if(s3_pending){if(!S3_Complete())return;g_stage3_phase++;}
  if(s3_module_run && g_stage3_phase<2U){
   if(!SingleTeach_ReferencesReady()){S3_Fail(9U);return;}
   /* 复用已有基准，仅允许工作位置回升，不重新回零。 */
   if(!it_at_top()){S3_Command(4U);return;}
   /* 任务调度已完成观察转臂，直接发布新姿态；载盘预取仍由原抓放流程处理。 */

#if APP_ZONE2_MISSION_ENABLE
   v9_cancel=0;
#endif
   g_stage3_phase=6U;g_stage3_state=2U;s3_stream_started=0U;S3_Pose();return;
  }
  if(g_stage3_phase==1U && StartupAxes_Holding() && g_extension_home_reference_valid &&
     g_extension_hold_confirmed)g_stage3_phase++;
  if(g_stage3_phase==0U && it_at_top()){g_stage3_phase++;return;}
#if APP_ZONE2_MISSION_ENABLE
  if(s3_module_run && AppZone2_StationApproaching() && g_chassis_auto_active && g_stage3_phase<2U)return;
#endif
  if(g_stage3_phase==6U){g_stage3_state=2U;S3_Pose();return;}
  if(g_stage3_phase==2U && g_stage3_task_run && g_stage3_config_ready){
   uint32_t slot=0U,item=g_stage3_test_first_item;
   while(slot<3U && g_stage3_slot_colors[slot]!=g_stage3_colors[item])slot++;
   if(slot>=3U){S3_Fail(9U);return;}
   g_it_carrier_deg=(float)(slot*120U);
   g_stage3_tray_prefetch_item=item;s3_tray_valid=1U;
   g_stage3_tray_prefetch_writes++;S3_Command(10U);return;
  }
  if(g_stage3_phase==4U){g_it_axes=SPF_EXT;g_it_extension_mm=0.0f;}
  if(g_stage3_phase==5U){g_it_axes=SPF_DM;g_it_dm_deg=S3_ObserveYaw(0U);}
  S3_Command(g_stage3_phase==0U && g_lift_ruler_controller.top_valid?4U:prep[g_stage3_phase]);return;
 }
 if(g_stage3_state==2U){
  int32_t right=g_stage3_right_um,forward=g_stage3_forward_um,yaw=g_stage3_yaw_mdeg,amount;
  float angle=(float)yaw/1000.0f;
  uint32_t axis;
#if APP_ZONE2_MISSION_ENABLE
  if(s3_module_run && !g_stage3_replay_state && Pixel_TimeoutRelease(s3_module_run)){
   g_stage3_timeout_release=1U;s3_stream_started=0U;
   S3_Pose();g_stage3_state=4U;return;
  }
  if(s3_module_run && !g_stage3_replay_state && s3_stream_started){
   if(g_source_align_command_seq!=s3_step_seq){s3_stream_started=0U;S3_Pose();return;}
   /* Stay in observation state 2: moving frames may steer but never authorize placement. */
  }
#endif
  {
   const uint32_t age_limit=s3_module_run?APP_ZONE2_XY_VISION_AGE_MS:160U;
   if(!s3_valid || !s3_seq || s3_age>age_limit || now-s3_rx_tick>age_limit-s3_age){
    return;
   }
  }
#if APP_ZONE2_MISSION_ENABLE
  if(s3_module_run && !g_stage3_replay_state){
   uint32_t submitted;
   if(s3_module_run<=6U){
    g_ring_review[s3_module_run-1U][0]=v9_observation.stage;
    g_ring_review[s3_module_run-1U][1]=s3_seq;
   }
   if(v9_observation.lock && (!v9_observation.hwt || V9_HwtReady())){
    if(s3_module_run<=6U)g_ring_review[s3_module_run-1U][2]=1U;
    if(s3_stream_started || SourceBodyStep_Busy() || AppZone2_StationApproaching()){
     if(SourceBodyStep_Stream(s3_module_run,g_stage3_pose,s3_seq,s3_rx_tick-s3_age,7U,0U,0.0f)!=2U)return;
     s3_stream_started=0U;
    }
   }else{
    submitted=SourceBodyStep_StreamStack(s3_module_run,g_stage3_pose,s3_seq,s3_rx_tick-s3_age,
      -(float)v9_observation.vy/1000.0f,(float)v9_observation.vx/1000.0f,(float)v9_observation.w/1000.0f);
    if(submitted){
     s3_step_seq=g_source_align_command_seq;
     s3_stream_started=1U;g_stage3_body_steps++;
    }
    return;
   }
  }
#endif
  if(s3_module_run || (g_stage3_error_norm_um<=S3_STRICT_NORM_UM && labs((long)g_stage3_error_yaw_mdeg)<=S3_STRICT_YAW_MDEG)){
   if(g_stage3_replay_state==1U){
    s3_replay_expected=0U;s3_replay_rejected=g_source_align_rejected;s3_replay_lock_cycle=g_low_wheel_hold_cycle;
    g_low_wheel_hold_ready=g_low_wheel_hold_stage=g_low_wheel_hold_request=0U;
    /* Host observation already includes the configured calibrated target offset. */
    g_stage3_integrated_compensation=1U;
    S3_Pose();g_stage3_state=4U;g_stage3_replay_state=3U;
    /* Close an existing correction chain before requesting fresh wheel hold. */
    if(g_source_align_chain_active)g_source_body_step_request=7U;
    return;
   }
#if APP_ZONE2_MISSION_ENABLE
   /* Motion-valid frames can finish braking, never certify static alignment. */
   if(s3_module_run && (s3_valid!=1U || SourceBodyStep_Busy() || g_chassis_auto_active)){
    if(s3_module_run<=6U)g_ring_review[s3_module_run-1U][2]=2U;
    return;
   }
   if(s3_module_run && s3_module_run<=6U)g_ring_review[s3_module_run-1U][2]=3U;
   if(s3_module_run && !AppZone2_StationVisualAligned(s3_module_run,g_stage3_run,
      g_stage3_pose,s3_seq,s3_rx_tick-s3_age))return;
#endif
   g_stage3_fast_align_tick=(uint32_t)xTaskGetTickCount();g_stage3_fast_timing_mask|=1U;
#if APP_ZONE2_MISSION_ENABLE
   if(s3_module_run && s3_module_run<=6U)g_ring_review[s3_module_run-1U][2]=4U;
   if(s3_module_run)Pixel_Record(s3_module_run,PX_LOCK,now);
#endif
   g_stage3_align_done=1U;S3_Pose();g_stage3_state=4U;
   if(g_source_align_chain_active)g_source_body_step_request=7U;return;
  }
  /* Unsupported sub-step motion is observed again; it is never rounded into
   * an invented movement or a new permanent fault. */
  if(labs((long)g_stage3_error_yaw_mdeg)>S3_STRICT_YAW_MDEG){
   if(!(fabsf(angle)>S3_STRICT_YAW_DEG)){g_stage3_motion_unusable++;s3_valid=0U;return;}
   s3_step_seq=g_source_align_command_seq;S3_Pose();g_stage3_state=3U;g_stage3_body_steps++;
   s3_fine_pose=g_stage3_pose;s3_fine_run=g_stage3_run;s3_fine_request=3U;
   g_source_align_turn_deg=angle>10.0f?10.0f:(angle< -10.0f?-10.0f:angle);g_source_body_step_request=3U;
  }else{
   axis=labs((long)right)>=labs((long)forward)?0U:1U;amount=axis?forward:right;
   if(labs((long)amount)<250L){g_stage3_motion_unusable++;s3_valid=0U;return;}
   s3_step_seq=g_source_align_command_seq;S3_Pose();g_stage3_state=3U;g_stage3_body_steps++;
   g_source_align_direction=axis?(amount>0?0U:3U):(amount>0?2U:1U);
   g_source_align_distance_mm=fabsf((float)amount)/1000.0f;
   if(g_source_align_distance_mm>30.0f)g_source_align_distance_mm=30.0f;
   s3_fine_pose=g_stage3_pose;s3_fine_run=g_stage3_run;s3_fine_request=2U;
   g_source_body_step_request=2U;
  }
  return;
 }
 if(g_stage3_state==3U){
  if(g_source_align_command_seq==s3_step_seq || g_source_body_step_state!=3U || g_chassis_auto_active)return;
  s3_stream_started=0U;g_stage3_state=2U;S3_Pose();return;
 }
 if(g_stage3_state==4U){
  if(g_source_body_step_request || g_source_align_chain_active)return;
#if APP_ZONE2_MISSION_ENABLE
  if(s3_module_run && g_stage3_cycle_mode==1U && !g_stage3_replay_state &&
     !g_stage3_timeout_release && !AppZone2_RoughAnchorReady(s3_module_run))return;
#endif
  if(!g_low_wheel_hold_ready){
   if(!g_low_wheel_hold_request && !g_low_wheel_hold_stage)g_low_wheel_hold_request=1U;
   if(g_low_wheel_hold_stage==99U)S3_Fail(12U);return;
  }
  if(g_stage3_align_done){
   Buzzer_StartTimed(2U,80U,80U);
  }
  if((g_stage3_align_done || g_stage3_timeout_release) && g_stage3_config_ready)S3_LockConfig();else g_stage3_state=7U;return;
 }
 if(g_stage3_state==7U){
  if(request==2U && !g_stage3_align_done && !g_stage3_timeout_release){
   if(!S3_Platform() || s3_pending || g_it_request || SourceBodyStep_Busy() ||
      g_source_body_step_request){g_stage3_rejected++;return;}
   g_low_wheel_hold_ready=g_low_wheel_hold_stage=g_low_wheel_hold_request=0U;
   g_stage3_phase=0U;g_stage3_state=1U;S3_Pose();return;
  }
  if(request==2U && (g_stage3_align_done || g_stage3_timeout_release) && g_stage3_config_ready && g_low_wheel_hold_ready && it_at_top())S3_LockConfig();
  return;
 }
 if(g_stage3_state==5U){
  uint32_t p=g_stage3_phase,target=g_stage3_item<3U?s3_positions[g_stage3_item]-1U:0U;
  if(s3_pending){
   uint32_t storage_exit=S3_StorageExitOwned();
   uint32_t carrier_lower=s3_cycle_mode==1U && g_stage3_phase==21U && s3_pending==3U;
   uint32_t recovery_xy=S3_FirstRecoveryTransfer(S3_RECOVER_FIRST_PHASE) &&
    s3_pending==3U && (it_command.axes_mask&SPF_DM);
   if(!S3_Complete())return;
   if(s3_ext_rehome_pending){s3_ext_rehome_pending=0U;return;}
   if(recovery_xy){g_stage3_phase=19U;return;}
   if(carrier_lower && s3_module_run){g_stage3_phase=28U;return;}
   if(carrier_lower){
    if(!S3_CarrierLowerConfirmed()){S3_Fail(12U);return;}
    s3_slot_lower_sequence=it_command.sequence;s3_slot_lower_item=g_stage3_item+1U;
   }
#if APP_ZONE2_MISSION_ENABLE
   /* The anticipatory IT3 completion skips phase8; retain its real slot-grip receipt. */
   if(S3_AnticipatoryOwned(7U) &&
      !S3_MapConfirm(s3_cycle_mode==1U?APP_ZONE2_ROUGH_SLOT_GRIP:APP_ZONE2_STORAGE_SLOT_GRIP))return;
#endif
   if(storage_exit && g_stage3_item+1U==s3_first+s3_count)s3_storage_exit_done=1U;
   if(p==S3_SYNC_RETURN_PHASE && s3_module_run && s3_round_trip &&
      g_stage3_item+1U<s3_first+s3_count && it_command.axes_mask==(SPF_DM|SPF_EXT|SPF_LIFT) &&
      it_command.goal.dm_deg==S3_TrayPickupYaw() &&
      (storage_exit || (s3_cycle_mode==1U && it_command.kind==SPF_CMD_STAGE3_FAST_TRANSFER)))
    s3_returned_to_tray=1U;
   if(p==19U){
    s3_low_handoff=0U;
   }
   if(it_stage3_ring_place_sent && (p==7U || p==S3_SYNC_PLACE_PHASE))
    g_stage3_phase=S3_SYNC_RETURN_PHASE;
   else g_stage3_phase=S3_AnticipatoryOwned(7U)?11U:g_stage3_phase+1U;
   p=g_stage3_phase;
  }
  /* Real referenced feedback satisfies ensure-top; never synthesize LRC DONE. */
  if((p==1U || (p==7U && !S3_AnticipatoryOwned(7U)) || (p==12U && !s3_round_trip)) && it_at_top()){g_stage3_phase++;return;}
  switch(p){
  case 0U:
   if(s3_round_trip && s3_tray_valid && g_stage3_tray_prefetch_item==g_stage3_item){
    g_stage3_phase++; /* Carrier PWM must not delay station motion. */
   }else S3_IndexItemSlot();
   break;
  case 1U:S3_Command(4U);break;
  case 2U:
   if(s3_round_trip)g_stage3_phase++;
   else S3_Axis(SPF_EXT,0.0f);
   break;
  case 3U:
   s3_preclose_started=0U;s3_preclose_tick=0U;s3_tray_grip_sent=s3_tray_grip_tick=0U;
   if(s3_round_trip){
    if(jiazhua(s3_module_run?S3_TASK_PRECLOSE_DEG:85.0f)!=1U){S3_Fail(7U);return;}
    s3_preclose_started=1U;s3_preclose_tick=now;
   }
   if(S3_RotateNeedsRehome()){s3_ext_rehome_pending=1U;S3_Axis(SPF_EXT,0.0f);break;}
   /* Do not submit the exact same yaw twice after a completed grouped return. */
   if(s3_returned_to_tray){
    s3_returned_to_tray=0U;
    if(it_at_top() && !Stage3_FastTransferStopPending() &&
       it_dm_fresh() && fabsf(g_dm_can2_logical_position_deg-S3_TrayPickupYaw())<=VEHICLE_CARRIER_YAW_DONE_DEG){
     g_stage3_phase=5U;S3_Axis(SPF_LIFT,s3_pick);break;
    }
   }
   S3_Axis(SPF_DM,S3_TrayPickupYaw());break;
  case 4U:
   if(s3_round_trip){
    /* Position arrival already releases this phase; no extra preclose dwell. */
    g_stage3_phase=5U;S3_Axis(SPF_LIFT,s3_pick);
   }
   else if(s3_preclose_started)g_stage3_phase++;
   break;
  case 5U:S3_Axis(SPF_LIFT,s3_pick);break;
  case 6U:
   if(!S3_AnticipatoryOwned(6U)){S3_Command(5U);break;}
   if(!S3_TrayGripElapsed())break;
   g_stage3_phase=7U;
   /* 夹紧等满后首个可用节拍提交抬升。 */
  case 7U:
   if(!S3_AnticipatoryOwned(7U)){S3_Command(4U);break;}
   if(!g_lift_ruler_controller.top_scale){S3_Fail(12U);break;}
   g_it_axes=SPF_DM|SPF_EXT|SPF_LIFT;g_it_dm_deg=s3_yaw[target];
   g_it_extension_mm=0.0f;g_it_lift_pulses=S3_SafeTopPulses();S3_Command(3U);break;
  case 8U:
#if APP_ZONE2_MISSION_ENABLE
   if(!S3_MapConfirm(s3_cycle_mode==1U?APP_ZONE2_ROUGH_SLOT_GRIP:APP_ZONE2_STORAGE_SLOT_GRIP))return;
#endif
   if(S3_RotateNeedsRehome()){s3_ext_rehome_pending=1U;S3_Axis(SPF_EXT,0.0f);break;}
   S3_Axis(SPF_DM,s3_yaw[target]);break;
  case S3_SYNC_PLACE_PHASE:

   if(s3_round_trip){
    if(!S3_PrefetchNextTray(g_stage3_item+1U))return;
    g_it_axes=SPF_EXT|SPF_LIFT;
    g_it_extension_mm=s3_x[target];
    g_it_lift_pulses=s3_depth[target];
    S3_Command(3U);
   }else S3_Axis(SPF_EXT,s3_x[target]);
   break;
  case 10U:
   if(s3_round_trip)g_stage3_phase++;
   else S3_Axis(SPF_LIFT,s3_depth[target]);
   break;
  case 11U:S3_Command(17U);break; /* Release for both round-trip and place-only tasks. */
  case S3_SYNC_RETURN_PHASE:
   if(S3_StorageExitScope()){
    g_it_axes=SPF_DM|SPF_EXT|SPF_LIFT;
    g_it_dm_deg=g_stage3_item+1U==s3_first+s3_count?0.0f:S3_TrayPickupYaw();
    g_it_extension_mm=0.0f;
    g_it_lift_pulses=S3_SafeTopPulses();S3_Command(3U);break;
   }
   if(s3_module_run && s3_cycle_mode!=1U){
    /* Existing round-trip X/Z group; yaw stays at the ring until both are DONE. */
    g_it_axes=SPF_EXT|SPF_LIFT;g_it_extension_mm=0.0f;
    g_it_lift_pulses=S3_SafeTopPulses();S3_Command(3U);break;
   }
   if(s3_module_run && s3_round_trip && s3_cycle_mode==1U &&
      g_stage3_item+1U<s3_first+s3_count){
    if(!g_lift_ruler_controller.top_scale){S3_Fail(12U);return;}
    if(!S3_PrefetchNextTray(g_stage3_item+1U))return;
    /* Retract X and raise Z together; release tray yaw during the rise. */
    g_it_axes=SPF_DM|SPF_EXT|SPF_LIFT;g_it_dm_deg=S3_TrayPickupYaw();
    g_it_extension_mm=0.0f;g_it_lift_pulses=S3_SafeTopPulses();
    S3_Command(3U);break;
   }
   if(s3_module_run && s3_round_trip && s3_cycle_mode==1U &&
      s3_first==0U && s3_count==3U && g_stage3_item==2U &&
      g_stage3_placed_count==2U){
    g_stage3_fast_place_tick=(uint32_t)xTaskGetTickCount();g_stage3_fast_timing_mask|=2U;
    if(!S3_PrefetchNextTray(s3_first))return;
    if(!g_lift_ruler_controller.top_scale){S3_Fail(12U);return;}
    s3_low_handoff=1U;
    g_it_axes=SPF_DM|SPF_EXT|SPF_LIFT;g_it_dm_deg=s3_yaw[s3_positions[s3_first]-1U];
    g_it_extension_mm=0.0f;g_it_lift_pulses=s3_depth[target]-S3_FAST_HANDOFF_OFFSET_PULSES;
    S3_Command(3U);break;
   }
   if(!s3_round_trip || (target!=1U && s3_cycle_mode!=1U)){S3_Command(4U);break;}
   g_it_axes=SPF_EXT|SPF_LIFT;
   g_it_extension_mm=0.0f;
   if(!g_lift_ruler_controller.top_scale){S3_Fail(12U);break;}
   if(s3_cycle_mode==1U && g_stage3_item+1U==s3_first+s3_count){
    g_stage3_fast_place_tick=(uint32_t)xTaskGetTickCount();g_stage3_fast_timing_mask|=2U;
    /* Full return at the third ring: recover from the established top/home pose. */
    s3_low_handoff=0U;
   }
   g_it_lift_pulses=S3_SafeTopPulses();
   S3_Command(3U);
   break;
  case 13U:
#if APP_ZONE2_MISSION_ENABLE
   if(s3_module_run){
    if(!S3_MapConfirm(s3_cycle_mode==1U?APP_ZONE2_ROUGH_PLACE:APP_ZONE2_STORAGE_PLACE))return;
    if(s3_cycle_mode==1U || s3_storage_exit_done ||
       ((s3_cycle_mode==0U || s3_cycle_mode==2U) && it_command.kind==SPF_CMD_STAGE3_STORAGE_EXIT) ||
       (s3_round_trip && it_command.kind==SPF_CMD_STAGE3_FAST_TRANSFER &&
        it_command.axes_mask==(SPF_EXT|SPF_LIFT) && it_command.goal.extension_mm==0.0f &&
        it_command.goal.lift_pulses==S3_SafeTopPulses() &&
        g_source_parallel_done_mask==(SPF_EXT|SPF_LIFT))){g_stage3_phase=30U;return;}
    S3_Axis(SPF_EXT,0.0f);break;
   }
#endif
   if(s3_round_trip && s3_cycle_mode==1U){g_stage3_phase=30U;return;}
   S3_Axis(SPF_EXT,0.0f);break;
  case 14U:
   if(s3_module_run){g_stage3_phase=30U;return;}
   if(s3_round_trip){g_stage3_phase=29U;S3_Command(17U);break;}
   g_stage3_placed_count++;
   if(++g_stage3_item<s3_first+s3_count){g_stage3_phase=0U;return;}
   if(s3_round_trip){g_stage3_state=6U;S3_Pose();return;}
   S3_Axis(SPF_DM,0.0f);break;
  case 30U:
   g_stage3_placed_count++;
   if(++g_stage3_item<s3_first+s3_count){g_stage3_phase=0U;return;}
   if(s3_count==3U && s3_first==0U && s3_cycle_mode!=2U && g_stage3_task_batch==1U){
    uint32_t i;
    for(i=0U;i<3U;i++){
     g_stage3_first_colors[i]=s3_colors[i];g_stage3_first_positions[i]=s3_positions[i];
    }
    g_stage3_first_mapping_valid=1U;
   }
   if(s3_cycle_mode==1U){
    if(s3_low_handoff!=2U)s3_tray_valid=0U;
    g_stage3_item=s3_first;g_stage3_phase=S3_RECOVER_FIRST_PHASE;return;
   }
  if(s3_module_run){g_stage3_phase=33U;return;}
   g_stage3_state=6U;S3_Pose();return;
  case 33U:
   if(s3_storage_exit_done && s3_module_run && (s3_cycle_mode==0U || s3_cycle_mode==2U) &&
      g_stage3_locked_run==g_stage3_run && s3_count && s3_first+s3_count<=3U &&
      g_stage3_item==s3_first+s3_count){
    g_stage3_phase=36U;return;
   }
   if(!it_at_top()){S3_Command(4U);break;}
#if !APP_MOTOR_OFFLINE_ONLY
   /* Last rough recovery already returned X to home and confirmed zero speed. */
   if(s3_module_run && s3_cycle_mode==1U && g_stage3_recovered_count==3U &&
      !VehicleSourceParallel_Owns() && g_source_parallel_state==3U &&
      vsp_group.command.sequence==it_command.sequence &&
      it_command.kind==SPF_CMD_STAGE3_LOADED_RETURN &&
      (g_source_parallel_done_mask&SPF_EXT) && it_command.goal.extension_mm==0.0f &&
      VSP_Position(6U,&vsp_axis[0]) &&
      fabsf(vsp_axis[0].current-g_extension_home_reference_deg)<=SOURCE_EXTENSION_ZERO_DONE_DEG){
    g_stage3_phase=35U;return;
   }
#endif
   g_stage3_phase=34U;
   return;
  case 34U:S3_Axis(SPF_EXT,0.0f);break;
  case 35U:S3_Axis(SPF_DM,0.0f);break;
  case 36U:g_stage3_state=6U;S3_Pose();return;
  case 15U:g_it_carrier_deg=240.0f;S3_Command(10U);break;
  case 16U:S3_Command(6U);break;
  /* Recover only after the three placement operations complete. */
  case S3_RECOVER_FIRST_PHASE:
   if(s3_low_handoff==2U && g_stage3_item==s3_first){
    if(S3_HandoffYawReady(target))g_stage3_phase=19U;
    return;
   }
   if(S3_FirstRecoveryTransfer(S3_RECOVER_FIRST_PHASE)){
    if(!it_at_top() || Stage3_FastTransferStopPending()){S3_Fail(12U);return;}
#if !APP_MOTOR_OFFLINE_ONLY
     if(s3_x[target]==0.0f && S3_ExtensionStoppedAtHome()){
      S3_Axis(SPF_DM,s3_yaw[target]);break;
     }
#endif
     g_it_axes=SPF_DM|SPF_EXT;g_it_dm_deg=s3_yaw[target];
    g_it_extension_mm=s3_x[target];g_it_lift_pulses=0.0f;S3_Command(3U);break;
   }
   if(!s3_round_trip){g_stage3_state=6U;S3_Pose();break;}
   S3_Axis(SPF_DM,s3_yaw[target]);break;
  case 18U:
   if(s3_cycle_mode==1U && (target==0U || target==2U)){g_stage3_phase=19U;return;}
#if !APP_MOTOR_OFFLINE_ONLY
   if(s3_module_run && s3_cycle_mode==1U && s3_x[target]==0.0f &&
      S3_ExtensionStoppedAtHome()){
    g_stage3_phase=19U;return;
   }
#endif
   S3_Axis(SPF_EXT,s3_x[target]);break;
  case 19U:
   s3_ring_grip_sent=s3_ring_grip_tick=0U;
   if(s3_cycle_mode==1U){
    if(!S3_PrefetchNextTray(g_stage3_item))break;
   }
#if !APP_MOTOR_OFFLINE_ONLY
   if(s3_cycle_mode==1U && target==1U && g_stage3_item==s3_first && s3_low_handoff==2U &&
      S3_ExtensionStoppedAtHome()){
    S3_Axis(SPF_LIFT,s3_recovery_depth[target]);break;
   }
#endif
   if(s3_cycle_mode==1U && (target==0U || target==2U || s3_low_handoff==2U)){
    g_it_axes=SPF_EXT|SPF_LIFT;g_it_extension_mm=s3_x[target];
    g_it_lift_pulses=s3_recovery_depth[target];S3_Command(3U);
   }else S3_Axis(SPF_LIFT,s3_recovery_depth[target]);
   break;
  case 20U:
   if(!S3_AnticipatoryOwned(20U)){S3_Command(5U);break;}
   if(!s3_ring_grip_sent){
    if(jiazhua(s3_module_run?S3_TASK_CLAMP_DEG:VEHICLE_GRIP_CLOSE_DEG)!=1U){S3_Fail(7U);return;}
    s3_ring_grip_sent=1U;s3_ring_grip_tick=(uint32_t)xTaskGetTickCount();
   }
   if((uint32_t)((uint32_t)xTaskGetTickCount()-s3_ring_grip_tick)>=VEHICLE_PICKUP_CLAMP_TO_LIFT_MS)
    g_stage3_phase=21U;
   break;
  case 21U:
#if APP_ZONE2_MISSION_ENABLE
   if(!S3_MapConfirm(APP_ZONE2_ROUGH_GRIP))return;
#endif
   if(s3_cycle_mode!=1U){S3_Command(4U);break;}
   if(!g_lift_ruler_controller.top_scale){S3_Fail(12U);break;}
   g_it_axes=SPF_DM|SPF_EXT|SPF_LIFT;g_it_dm_deg=s3_carrier;g_it_extension_mm=0.0f;
   g_it_lift_pulses=S3_SafeTopPulses();S3_Command(3U);break;
  case 22U:
   if(s3_cycle_mode==1U){
    if(it_at_top() && s3_tray_valid && g_stage3_tray_prefetch_item==g_stage3_item){
     g_stage3_phase=26U;return; /* v1.11锛氱湡瀹炲洖鐩楧ONE鐩存帴鏉剧埅锛屼笉棰濆涓嬮檷銆?*/
    }
    g_stage3_phase=24U;return;
   }
   S3_Axis(SPF_EXT,0.0f);break;
  case 23U:S3_Axis(SPF_DM,s3_carrier);break;
  case 24U:
   if(s3_cycle_mode!=1U){S3_IndexItemSlot();break;}
   if(s3_tray_valid && g_stage3_tray_prefetch_item==g_stage3_item)g_stage3_phase=26U;
   break;
  case 25U:
   if(s3_cycle_mode==1U){
    if(!it_at_top()){g_stage3_phase=24U;S3_Command(4U);break;}
    s3_slot_lower_sequence=s3_slot_lower_item=0U;
    S3_Axis(SPF_LIFT,s3_slot_release_base+(float)SPF_CARRIER_EXTRA_DOWN_PULSES);break;
   }
   if(it_at_top())g_stage3_phase++;else S3_Command(4U);
   break;
  case 26U:
   if(s3_cycle_mode==1U && !S3_CarrierReleaseAllowed()){S3_Fail(12U);return;}
   S3_Command(17U);break;
  case 27U:
   if(s3_cycle_mode==1U){g_stage3_phase=28U;return;}
   S3_Command(4U);break; /* Other modes retain their existing return. */
  case 28U:
#if APP_ZONE2_MISSION_ENABLE
   if(!S3_MapConfirm(APP_ZONE2_ROUGH_SLOT))return;
#endif
   g_stage3_recovered_count++;
   if(++g_stage3_item<s3_first+s3_count)g_stage3_phase=S3_RECOVER_FIRST_PHASE;
   else if(s3_cycle_mode==1U)g_stage3_phase=s3_module_run?33U:31U;
   else {g_stage3_state=6U;S3_Pose();}
   break;
  case 31U:S3_Axis(SPF_DM,0.0f);break;
  case 32U:
   g_stage3_fast_recover_tick=(uint32_t)xTaskGetTickCount();g_stage3_fast_timing_mask|=4U;
   g_stage3_state=6U;S3_Pose();return;
  default:S3_Fail(12U);break;
  }
 }
}
