/* The six Emm nodes share CAN1. Wheels only stage here; the arm owner
 * transmits the existing broadcast once the X/Z commands are also queued. */
enum { SC_SIDE_IDLE, SC_SIDE_PLANNED, SC_SIDE_STAGING, SC_SIDE_READY, SC_SIDE_RELEASED, SC_SIDE_FAILED };
static uint32_t sc_side_offset;
volatile uint32_t g_source_side_phase,g_source_side_wheel,g_source_side_reverse;
volatile uint32_t g_source_side_fault_phase,g_source_side_start_ms;

/* Per-piece evidence remains available after handoff. Masks use wheel bits 0..3.
 * Status: 0=no shift, 1=running, 2=within window, 3=deadline, 4=interrupted. */
#define SC_SIDE_DIAG_MS 2000U
#define SC_SIDE_DIAG_FIRST_MS 800U
#define SC_SIDE_DIAG_SPACING_MS 40U
#define SC_SIDE_ENCODER_TARGET 4055
#define SC_SIDE_ENCODER_TOLERANCE 136
#define SC_SIDE_RETRY_MS 200U
typedef struct {
 uint32_t run,reverse,status,baseline_mask,sample_mask,pass_mask;
 int64_t error[4];
} SC_SideDiagnostic;
volatile SC_SideDiagnostic g_source_side_diag[3];
static uint32_t sc_side_diag_item,sc_side_diag_next,sc_side_diag_due_elapsed;
enum { SC_SIDE_TX_NO_FAILURE, SC_SIDE_TX_NOT_SUBMITTED, SC_SIDE_TX_UNCERTAIN };
volatile uint32_t g_source_side_stage_failed_wheel,g_source_side_broadcast_failure;
static uint32_t SC_SideStagingFailed(void)
{return g_source_side_phase==SC_SIDE_FAILED && g_source_side_stage_failed_wheel!=0U;}
static uint32_t SC_SideBroadcastNotSubmitted(void)
{return g_source_side_phase==SC_SIDE_FAILED && g_source_side_broadcast_failure==SC_SIDE_TX_NOT_SUBMITTED;}
static uint32_t SC_SideStartFailed(void)
{
 return g_source_side_phase==SC_SIDE_FAILED &&
  (g_source_side_stage_failed_wheel || g_source_side_broadcast_failure!=SC_SIDE_TX_NO_FAILURE);
}
static int64_t sc_side_origin[4];
/* Result: 0=none, 1=draining STOP, 2=confirmed, 3=VM cut fallback,
 * 4=VM already unavailable, 5=unreleased batch cut. */
enum { SC_SIDE_STOP_NONE, SC_SIDE_STOP_PENDING, SC_SIDE_STOP_CONFIRMED,
       SC_SIDE_STOP_CUT, SC_SIDE_STOP_VM_OFF, SC_SIDE_STOP_CACHE_CUT };
volatile uint32_t g_source_side_stop_result,g_source_side_stop_ack_mask,g_source_side_abort_ms;
static uint32_t sc_side_stop_next,sc_side_stop_dm;

static uint32_t SC_SideFaultStopPending(void)
{return g_source_side_stop_result==SC_SIDE_STOP_PENDING;}

/* Fault only. Continue existing arm STOP service and stop the four wheels
 * independently of optional encoder diagnostics. No new motion is scheduled. */
static void SC_SideFaultStopService(void)
{
 PowerCommandStatus power;
 uint32_t i,bit;
 if(!SC_SideFaultStopPending())return;
 Power_ReadCommandStatus(&power);
 if(!power.active || !g_startup_axes_vm_request){
  g_source_side_stop_result=SC_SIDE_STOP_VM_OFF;
  return;
 }
 if(g_source_side_stop_ack_mask==15U && !Low_Busy() && !VehicleSourceParallel_Owns() &&
    !g_dm_jog_request && !DM_CAN2_JogIsBusy() &&
    (!sc_side_stop_dm || (!g_dm_posvel_holding && g_dm_jog_stop_result==1U))){
  g_source_side_stop_result=SC_SIDE_STOP_CONFIRMED;
  return;
 }
 if((uint32_t)xTaskGetTickCount()-g_source_side_abort_ms>=pdMS_TO_TICKS(MOTION_STOP_ACK_WAIT_MS)){
  g_source_side_stop_result=SC_SIDE_STOP_CUT;
  CAN1_SourceSideAbort();
  return;
 }
 for(i=0U;i<4U;i++){
  const uint32_t wheel=sc_side_stop_next++&3U;
  bit=1U<<wheel;
  if(g_source_side_stop_ack_mask&bit)continue;
  if(CAN1_SourceSideStopWheel((uint8_t)(wheel+1U)))g_source_side_stop_ack_mask|=bit;
  break;
 }
}

static uint32_t SC_SideRetryExpired(uint32_t now)
{return sc_side_retry_frame && now-sc_side_retry_start>=SC_SIDE_RETRY_MS;}

static uint32_t SC_SideRetryFrameUsable(void)
{
 return !sc_side_retry_frame || ((int32_t)(sc_frame-sc_side_retry_frame)>0 &&
  sc_rx_tick-sc_side_retry_start<=SC_SIDE_RETRY_MS);
}

static void SC_SideRetryRemember(uint32_t now)
{
 if(!sc_side_retry_frame)sc_side_retry_start=now;
 sc_side_retry_frame=sc_frame;
}

static void SC_SideDiagnosticService(void)
{
 volatile SC_SideDiagnostic *d=&g_source_side_diag[sc_side_diag_item];
 uint32_t now=(uint32_t)xTaskGetTickCount(),elapsed=now-g_source_side_start_ms,i,bit,counts;
 uint8_t sign;
 int64_t target;
 if(d->status!=1U)return;
 if(!it_platform() || g_chassis_auto_active || g_low_request==9U ||
    g_it_request==9U || g_source_cycle_request==9U){
  d->status=4U;return;
 }
 if(elapsed>=SC_SIDE_DIAG_MS){d->status=3U;return;}
 if(elapsed<sc_side_diag_due_elapsed)return;
 sc_side_diag_due_elapsed=elapsed+SC_SIDE_DIAG_SPACING_MS;
 i=sc_side_diag_next++ & 3U;bit=1U<<i;
 if(!(d->baseline_mask&bit) || (d->pass_mask&bit))return;
 if(!CAN1_ReadWheelPositionDiagnostic((uint8_t)(i+1U),&sign,&counts))return;
 if((uint32_t)xTaskGetTickCount()-g_source_side_start_ms>=SC_SIDE_DIAG_MS){
  d->status=3U;return;
 }
 target=((i<2U)^d->reverse)?-SC_SIDE_ENCODER_TARGET:SC_SIDE_ENCODER_TARGET;
 d->error[i]=(sign?-(int64_t)counts:(int64_t)counts)-sc_side_origin[i]-target;
 d->sample_mask|=bit;
 if(d->error[i]>=-SC_SIDE_ENCODER_TOLERANCE && d->error[i]<=SC_SIDE_ENCODER_TOLERANCE)
  d->pass_mask|=bit;
 if(d->pass_mask==15U)d->status=2U;
}

static void SC_SideAbort(void)
{
 uint32_t phase=g_source_side_phase;
 if(g_source_side_diag[sc_side_diag_item].status==1U)g_source_side_diag[sc_side_diag_item].status=4U;
 if(phase==SC_SIDE_IDLE || phase==SC_SIDE_FAILED)return;
 g_source_side_fault_phase=phase;
 g_source_side_abort_ms=(uint32_t)xTaskGetTickCount();
 g_source_side_phase=SC_SIDE_FAILED;
 if(phase==SC_SIDE_STAGING || phase==SC_SIDE_READY){
  /* A later broadcast could execute an unknown partial batch. */
  g_source_side_stop_result=SC_SIDE_STOP_CACHE_CUT;
  CAN1_SourceSideAbort();
 }else if(phase==SC_SIDE_RELEASED){
  g_source_side_stop_ack_mask=sc_side_stop_next=0U;
  sc_side_stop_dm=g_dm_posvel_holding || DM_CAN2_JogIsBusy() || g_dm_jog_request==3U;
  g_source_side_stop_result=SC_SIDE_STOP_PENDING;
 }
}

static void SC_SideBroadcastFailed(uint32_t mailbox_submitted)
{
 /* Only a side batch with four cached wheels owns this failure. */
 if(g_source_side_phase!=SC_SIDE_READY)return;
 g_source_side_broadcast_failure=mailbox_submitted?SC_SIDE_TX_UNCERTAIN:SC_SIDE_TX_NOT_SUBMITTED;
 SC_SideAbort();
}

static void SC_SideDiscardPlan(void)
{
 if(g_source_side_phase==SC_SIDE_PLANNED)g_source_side_phase=SC_SIDE_IDLE;
}

static uint32_t SC_SidePlan(uint32_t reverse)
{
 (void)reverse;
 if(g_source_side_phase!=SC_SIDE_IDLE || !it_platform() ||
    !SingleTeach_ReferencesReady() || g_source_cycle_item>=3U)
  return APP_SOURCE_SIDE_REJECT;
 if(!it_at_top() || g_chassis_auto_active || g_chassis_auto_request ||
    VehicleArm_Busy() || SourceBodyStep_Busy() || SourceBodyStep_WheelWindow())
  return APP_SOURCE_SIDE_TRANSIENT;
 sc_side_offset=0U;
 return APP_SOURCE_SIDE_CLEAR;
}
/* SPF prepare invokes one axis per service pass. Stage at most one wheel
 * per pass before proceeding to the normal arm-axis prepare. */
static uint32_t SC_SidePreparePickup(void)
{
 CanRxMsg reply;
 uint8_t sign;
 uint32_t counts;
 const uint32_t phase=g_source_side_phase;
 if(phase==SC_SIDE_IDLE || phase==SC_SIDE_READY)return 1U;
 if(phase!=SC_SIDE_PLANNED && phase!=SC_SIDE_STAGING)return 2U;
 if(!it_platform() || g_source_cycle_request==9U || g_low_request==9U || g_it_request==9U){
  SC_SideAbort();
  return 2U;
 }
 g_source_side_phase=SC_SIDE_STAGING;
 g_source_side_wheel++;
 if(CAN1_SourceSideStage((uint8_t)g_source_side_wheel,(uint8_t)g_source_side_reverse,&reply)!=1U){
  g_source_side_stage_failed_wheel=g_source_side_wheel;
  SC_SideAbort();
  return 2U;
 }
 /* Sample this wheel before the shared trigger; a missing sample never
  * delays the next prepare pass or changes the motion result. */
 if(CAN1_ReadWheelPositionDiagnostic((uint8_t)g_source_side_wheel,&sign,&counts)){
  const uint32_t i=g_source_side_wheel-1U;
  sc_side_origin[i]=sign?-(int64_t)counts:(int64_t)counts;
  g_source_side_diag[sc_side_diag_item].baseline_mask|=1U<<i;
 }
 if(g_source_side_wheel==4U)g_source_side_phase=SC_SIDE_READY;
 return 0U;
}

static uint32_t SC_SideReadyForPickup(void)
{return g_source_side_phase==SC_SIDE_IDLE || g_source_side_phase==SC_SIDE_READY;}

static void SC_SidePickupReleased(uint32_t now)
{
 if(g_source_side_phase!=SC_SIDE_READY)return;
 sc_side_offset=!g_source_side_reverse;
 g_source_side_start_ms=now;
 g_source_side_phase=SC_SIDE_RELEASED;
 sc_side_diag_due_elapsed=SC_SIDE_DIAG_FIRST_MS;
 g_source_side_diag[sc_side_diag_item].status=1U;
}

static void SC_SidePickupHandoff(void)
{
 if(g_source_side_phase==SC_SIDE_RELEASED)g_source_side_phase=SC_SIDE_IDLE;
}
