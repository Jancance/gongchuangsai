# Run from repository root with Python 3 and GCC. No hardware access.
import json,struct
from pathlib import Path
rows=[]
log=next(Path('工创赛/evidence/field-logs').rglob('*204034*.jsonl'))
for t in map(json.loads,log.read_bytes().splitlines()):
 if 244268<=t.get('xTickCount',0)<=622216:
  o=struct.unpack('<8I8i',bytes.fromhex(t['v9_observation']))
  if o[10]==-8000:rows.append([t['xTickCount'],*t['s_trace_pose'][2:],o[10]])
assert len(rows)==2000
from pathlib import Path
import subprocess,re,tempfile,os
u=Path('3.stm32f407工程/CHASSIS/USER')
def read(f):return f.read_text(encoding='latin1')
def cut(s,x,y):return s[s.index(x):s.index(y,s.index(x))]
az=read(u/'app_zone2.c');stage=read(u/'stage3_cycle.inc');nav=read(u/'zone2_nav_schedule.c')
c='#include <stdio.h>\n#include <stdint.h>\n#include <assert.h>\n#include <math.h>\n#define APP_ZONE2_RADAR_NAV_ENABLE 1\n#define APP_ZONE2_SOURCE 1\n#define APP_ZONE2_STORAGE_BASE 3\n#define APP_ZONE2_STORAGE_STACK 4\n#define STATION_BODY_IDLE 0\n#define FUSION_BOXES 8\n#define FIELD_SIZE_MM 2400\n#define ZONE2_STATION_WAIT 12\nstatic unsigned g_zone2_phase=ZONE2_STATION_WAIT,s_station_incoming;\n#define STATION_STOP_DEG 0.15f\n#define STATION_MIN_TRANSLATION_MM 0.25f\n#define STATION_STEP_DEG 8.0f\ntypedef struct {float x_mm,y_mm;} FusionPoint;\ntypedef struct {float min_x,min_y,max_x,max_y;} FusionBox;\ntypedef struct {FusionPoint position;float heading_deg;} FusionObservation;\ntypedef struct {unsigned request,pose,frame,observed_ms;float amount,right_mm;unsigned direction;float turn_deg;} StationVision;\nstatic struct {struct {unsigned kind,ticket;} station;unsigned station_result;} s_mission;\nstatic struct {float position_budget_mm,heading_budget_deg;} s_config={5,1};\nstatic struct {unsigned phase;FusionPoint target,anchor;float target_yaw,nominal_yaw;unsigned started_ms;} s_station_body;\nstatic struct {unsigned run_id;struct {struct {unsigned map_generation;} context;} map;\nstruct {struct {struct {unsigned run_id,map_version;} identity;unsigned box_count;FusionBox boxes[8];} input;} plan;} s_schedule;\n'.replace('float target_yaw,nominal_yaw;', 'float target_yaw,nominal_yaw;unsigned source_yaw_correction;')
c+='#include <float.h>\n#include <stddef.h>\n#define APP_ZONE2_ROUGH 2\nstatic float s_live_map_heading_deg;\n'
params=az+'\n'+read(u/'vehicle_tuning.h')+'\n'+read(u/'../../USER/vehicle_parameters.h')+'\n'+read(u/'fusion_motion.h')+'\n'+read(u/'zdt_emm_config.h')
for k in 'ZONE2_DEG_TO_RAD STATION_STEP_MM STATION_COARSE_STEP_MM STATION_SWEEP_RESERVE_MM SOURCE_X_BIAS_MM STATION_VISION_XY VEHICLE_BODY_LENGTH_MM VEHICLE_BODY_WIDTH_MM STATION_STOP_MM SOURCE_YAW_STEP_DEG SOURCE_YAW_MAX_DEG_S STATION_CORRECTION_SPEED_SCALE VEHICLE_WHEEL_DIAMETER_MM VEHICLE_TRACK_WIDTH_MM VEHICLE_WHEELBASE_MM FUSION_MOTION_FEEDBACK_PERIOD_MS ZDT_EMM_SPEED_INPUT_DIV10 ZDT_EMM_RPM_TO_RAW ZDT_EMM_APP_MAX_SPEED_RAW ZDT_EMM_APP_MAX_SPEED_RPM ZONE2_ROUGH_STATION_HEADING_DEG ZONE2_RADAR_STATION_HEADING_DEG'.split():c+=re.search('^#define '+k+' .*',params,re.M)[0]+'\n'
c+=cut(read(u/'chassis_kinematics.h'),'#define CHASSIS_WHEEL_COUNT','} ChassisMotorCommand;')+'} ChassisMotorCommand;\n'
c+=cut(read(u/'chassis_kinematics.c'),'#define CHASSIS_PI','uint32_t Chassis_DriverFeedbackToLogical')
c+=cut(az,'static float Zone2_StationHeadingTolerance','\n}')+'\n}\n'
c+=cut(az,'static struct {\n    FusionPoint target;\n    uint32_t run,pose,frame','static uint32_t s_station_translation_epoch')
c+=cut(az,'static float station_translation_support','uint32_t AppZone2_SourceSideClear')
c+=cut(read(u/'v9.h'),'typedef struct','extern V9Speed')
c+='''
static unsigned v9_cancel;
static unsigned now_ms(void){return 1000;}
static unsigned station_age_limit(void){return s_mission.station.kind==4?500:160;}
'''
c+=cut(az,'static uint32_t station_observation_fresh(uint32_t observed_ms,uint32_t now)\n{','static uint32_t station_vision_stream(').replace('s_station_body.ready_ms','0U')
c+='#define taskENTER_CRITICAL()\n#define taskEXIT_CRITICAL()\nstatic V9Speed v9_observation;\n'
c+=read(u/'v9_drive.inc')
c+=r"""
int main(void){
 ChassisMotorCommand cmd[4];unsigned at=0,t;
 FusionObservation p;
 s_schedule.plan.input.box_count=2;
 s_schedule.plan.input.boxes[0]=(FusionBox){0,910,150,1490};
 s_schedule.plan.input.boxes[1]=(FusionBox){910,2250,1490,2400};
 s_schedule.run_id=s_schedule.plan.input.identity.run_id=1;
 s_schedule.map.context.map_generation=s_schedule.plan.input.identity.map_version=1;
 s_mission.station.ticket=v9_active.run=3;v9_active.valid=2;
 s_mission.station.kind=v9_active.mode=3;v9_active.stamp=950;
 int hit[4]={0};int n=0,pass=0,first=0,zero=0;
 while(scanf("%u %f %f %f %d",&t,&p.position.x_mm,&p.position.y_mm,&p.heading_deg,&v9_active.w)==5){
 n++; int ok=V9_Commands(&p,cmd,&at,60);pass+=ok;if(ok&&!first)first=t;

 }
 printf("yellow %d %d %d %d ",hit[0],hit[1],hit[2],hit[3]);printf("N %d passed %d first %d\n",n,pass,first);
}
"""
# Count yellow-zone rejections, keep the production decision intact.
c=c.replace("int hit[4]={0};","").replace("static uint32_t station_step_clear(", "static int hit[4]; static uint32_t station_step_clear(",1)
c=c.replace("return 0U;\n            g_storage_clearance_passes++;","{hit[i]++;return 0U;}\n            g_storage_clearance_passes++;")
with tempfile.TemporaryDirectory() as td:
 f=Path(td)/'test.c';f.write_text(c,encoding='latin1');exe=f.with_suffix('.exe')
 subprocess.run(['gcc','-std=c99',str(f),'-o',str(exe)],check=True)
 print(rows[0],rows[-1])
 for dx,dy in [(0,0),(-5,0),(0,5),(-10,10)]:
  inp=''.join(f'{t} {x+dx} {y+dy} {h} {r}\n' for t,x,y,h,r in rows)
  print(dx,dy,subprocess.check_output([str(exe)],input=inp.encode()).decode())
