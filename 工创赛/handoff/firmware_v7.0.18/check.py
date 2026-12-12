from pathlib import Path
import subprocess
h=Path(__file__).resolve().parent
u=h/'3.stm32f407工程/CHASSIS/USER'
servo=(h/'3.stm32f407工程/CHASSIS/HARDWARE/RADAR_SERVO/radar_servo_config.h').read_text('latin1')
assert '#define RADAR_SERVO2_INIT_DEG 77.0f' in servo
assert '#define RADAR_SERVO2_DEPLOY_DEG 176.0f' in servo
v=(u/'vehicle_source_parallel.inc').read_text('latin1')
def part(s,a,b):
 i=s.index(a);return s[i:s.index(b,i)]
stage3 = (u / "stage3_cycle.inc").read_text("latin1")
assert "#define S3_EXT_REHOME_MAX_TRIES 3U" in stage3
phase3 = part(stage3, "  case 3U:", "  case 4U:")
phase8 = part(stage3, "  case 8U:", "  case S3_SYNC_PLACE_PHASE:")
assert "S3_RotateNeedsRehome()" in phase3 and "S3_RotateNeedsRehome()" in phase8
assert "if(s3_ext_rehome_pending){s3_ext_rehome_pending=0U;return;}" in stage3
returned = part(stage3, "  case S3_SYNC_RETURN_PHASE:", "  case 13U:")
assert "g_stage3_item+1U<s3_first+s3_count" in returned
assert "g_it_axes=SPF_DM|SPF_EXT|SPF_LIFT;g_it_dm_deg=s3_carrier" in returned
assert "s3_first==0U && s3_count==3U && g_stage3_item==2U" in returned
assert "s3_low_handoff=1U;\n    if(!g_lift_ruler_controller.top_scale)" in returned
assert "g_it_axes=SPF_DM|SPF_EXT|SPF_LIFT;" in returned
recover = part(stage3, "  case 18U:", "  case 20U:")
assert "target==0U || target==2U" in recover
assert "SPF_EXT|SPF_LIFT" in recover
def fn(s):
 return part(s,'void VehicleArm_SourceParallelMonitorService(void)\n{','\n}')+'\n}\n'
c=r'''
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "source_parallel_flow.h"
#include "zone2_nav_path.c"
#include "field_map.c"
'''
c+=part(v,'typedef struct {uint32_t phase','static uint32_t VSP_ZDescending(')
c+=r'''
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
'''

c+=fn((u/'vehicle_arm.c').read_text())
c+=r'''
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
'''
(h/'check.c').write_text(c,encoding='latin1')
cmd=['gcc','-I',str(u),'-I',str(u.parent/'HARDWARE/RADAR_V6'),'-DAPP_ZONE2_RADAR_NAV_ENABLE=1','-DAPP_ZONE2_LOCAL_ASTAR=1','-DAPP_ZONE2_MISSION_ENABLE=1','-DAPP_ZONE2_CHASSIS_ONLY=0','-DAPP_MOTOR_OFFLINE_ONLY=0','-DAPP_ZONE2_NAV_MOTION_ENABLE=1','-DAPP_CONTINUOUS_MAP_ENABLE=1','-DAPP_MAP_NAV_RESIDUAL_ENABLE=1','-DICM45686_SAMPLE_ONLY=0','-DAPP_ZONE2_NAV_ENABLE=1','-flto','-fwhole-program','-O2','check.c','-o','check.exe']
subprocess.run(cmd,cwd=h,check=True)
r=subprocess.check_output([str(h/'check.exe')],cwd=h)
(h/'check.log').write_bytes(r);print(r.decode(),end='')
print('PASS radar servo2 standby 77 degrees and deployed 176 degrees')
