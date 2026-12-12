
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "source_parallel_flow.h"
#include "zone2_nav_path.c"
#include "field_map.c"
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
 return error>= -SOURCE_TOP_TOLERANCE_DEG;
}

static uint32_t g_it_cause,g_low_fault,g_stage3_fault,g_safety_fault,g_rtos_fault,g_can_ctrl_fault_latched,vsp_owned,stopped;
static SPF_Group vsp_group;
static struct {uint8_t Data[8];} s_rx;
#define VSP_Stop(ctx,bit) 1
#define VSP_Query(node,cmd,n) 1
#define VSP_Position(node,a) 1
#define VSP_StationHeightReached(a) 1
#define VSP_PollFailure(...) ((void)0)
#define it_fail(n) (g_it_cause=(n))
#define ChassisAuto_RequestStop() (stopped=1)
#define xTaskGetTickCount() 0U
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

unsigned run(int index,int goal,float remaining,int confirmed,int flags){
 memset(vsp_watch_axis,0,sizeof vsp_watch_axis);
 memset(vsp_watch_group,0,sizeof vsp_watch_group);
 g_it_cause=g_vsp_watch_fault=stopped=vsp_watch_stop_mask=0;
 vsp_watch_mask=index?SPF_LIFT:SPF_EXT;
 VSP_Axis *a=&vsp_watch_axis[index];SPF_Group *g=&vsp_watch_group[index];
 g->command.kind=SPF_CMD_PICK;g->command.sequence=31;
 g->command.lift_limit_pulses=SPF_SOURCE_TASK_MAX_LIFT_PULSES;
 g->command.goal.lift_pulses=goal;
 g_source_pick_z_confirm.sequence=confirmed==2?30:31;
 g_source_pick_z_confirm.state=confirmed?VSP_PICK_Z_RECOVERED:0;
 a->before=600*360.f/3200;a->goal=goal*360.f/3200;
 a->current=a->goal-remaining*45.f;
 vsp_watch_corridor[index]=index?SOURCE_LIFT_MOVING_CORRIDOR_DEG:SOURCE_EXTENSION_CORRIDOR_DEG;
 a->phase=flags<0?1:0;s_rx.Data[1]=flags;
 VehicleArm_SourceParallelMonitorService();
 assert(!!stopped==!!g_vsp_watch_fault);
 return g_vsp_watch_fault;
}
int main(void){
 for(int z=29700;z<=33700;z+=4000){
  for(int i=2;i<=30;i++){

   assert(!run(1,z,i,0,-1));
   assert(!run(1,z,i,2,-1));
   assert(run(1,z,i,1,-1)==SPF_POLL_POSITION_WINDOW);
  }
  assert(run(1,z,-3,0,-1)==SPF_POLL_POSITION_WINDOW);
  assert(run(1,z,100,0,-1)==SPF_POLL_POSITION_WINDOW);
  assert(run(0,z,-20,0,-1)==SPF_POLL_POSITION_WINDOW);
  assert(run(1,z,0,0,5)==SPF_POLL_Z_STALL);
  assert(run(1,z,0,0,9)==SPF_POLL_AXIS_PROTECT);
  assert(run(1,z,0,0,0)==SPF_POLL_AXIS_DISABLED);
 }
 puts("PASS 56 position monitor cases, confirmed/stale sequence, bounds, stall, protect, disabled");
 for(int i=1;i<=4;i+=3){
  Zone2NavLeg leg; FusionPoint p;
  assert(Zone2NavPath_Leg(2,i,&leg)&&leg.goal==14);
  assert(Zone2NavPath_Station(leg.goal,&p)&&p.x_mm==2090&&p.y_mm==1220);
  printf("PASS leg %d goal %d (%.0f,%.0f)\n",i+1,leg.goal,p.x_mm,p.y_mm);
 }
}
