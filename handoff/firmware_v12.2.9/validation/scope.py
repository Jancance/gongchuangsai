from pathlib import Path
import subprocess,tempfile
p=next(Path().glob('3.*'))/'CHASSIS/USER'
a=(p/'app_zone2.c').read_text('latin1')
v=(p/'v9_drive.inc').read_text('latin1')
assert 'reserve,coupled))' in a and 'coupled=visual && !yaw_only' in a
assert 'SOURCE_YAW_STEP_DEG,0U)' in a and 'STATION_STEP_DEG,0U)' in a
assert 'STATION_STEP_DEG,1U)' in a and 'storage_short_target' not in a
assert 'g_visual_clearance_conflicts[station.leg-2U]=0U' in a
c="""
#include <stdint.h>
#include <math.h>
#include <assert.h>
#include <string.h>
#define ZONE2_DEG_TO_RAD .01745329252f
#define APP_ZONE2_STORAGE_STACK 4
#define ZDT_EMM_RPM_TO_RAW 1
#define STATION_SWEEP_RESERVE_MM 10
typedef struct{float x_mm,y_mm;} FusionPoint;
typedef struct{FusionPoint position;float heading_deg;} FusionObservation;
typedef struct{int direction,speed_raw;} ChassisMotorCommand;
typedef struct{float vx_mm_s,vy_mm_s,wz_rad_s;} ChassisBodyVelocity;
typedef struct{float rpm[4];} ChassisWheelSpeeds;
struct {struct{int kind;}station;} s_mission;
struct {FusionPoint target;float target_yaw;} s_station_body;
int g_chassis_geometry,g_chassis_forward_direction[4],g_pixel_trace[6],*pixel_trace;
int clearOK,healthy,calls;
int station_step_clear(FusionPoint a,FusionPoint b,float h,float t,float r){calls++;return clearOK;}
int Chassis_Inverse(int*g,ChassisBodyVelocity*b,float l,ChassisWheelSpeeds*w,int n){
*w=(ChassisWheelSpeeds){{10,20,30,40}};return healthy;}
int Chassis_EncodeEmm(ChassisWheelSpeeds*w,int l,ChassisMotorCommand*m){
for(int i=0;i<4;i++)m[i]=(ChassisMotorCommand){0,w->rpm[i]};return 1;}
int Chassis_Forward(int*g,ChassisWheelSpeeds*w,ChassisBodyVelocity*b){return 1;}
"""
c+=a[a.index('volatile uint32_t g_visual_clearance_conflicts'):a.index('static uint32_t station_step_target(')]
c+=v[v.index('static uint32_t Pixel_Mix'):v.index('/* Once per accepted')]
c+="""
int main(void){
int kinds[]={1,2,3,1,2,4};
FusionObservation pose={{288.697f,1000},-89.78f};
ChassisMotorCommand m[4],ref[4];uint32_t at;
for(int i=0;i<6;i++){
 pixel_trace=&g_pixel_trace[i];s_mission.station.kind=kinds[i];
 for(int vis=0;vis<2;vis++)for(clearOK=0;clearOK<2;clearOK++){
 assert(station_clearance_blocks(pose.position,pose.position,0,0,10,vis)==(!clearOK&&!vis));}
 assert(g_visual_clearance_conflicts[i]==1);
 for(int mode=0;mode<3;mode++){
 float x=mode==1?0:12,y=mode==1?0:-20,t=mode==0?0:2;
 healthy=1;clearOK=1;
 assert(Pixel_Mix(&pose,ref,&at,50,x,y,t)&&!at);
 FusionPoint q=s_station_body.target;float h=s_station_body.target_yaw;
 clearOK=0;s_station_body.target=(FusionPoint){0};s_station_body.target_yaw=0;
 assert(Pixel_Mix(&pose,m,&at,50,x,y,t)&&!at);
 assert(!memcmp(m,ref,sizeof m)&&s_station_body.target.x_mm==q.x_mm&&s_station_body.target.y_mm==q.y_mm&&s_station_body.target_yaw==h);
 healthy=0;assert(!Pixel_Mix(&pose,m,&at,50,x,y,t));
 assert(Pixel_Mix(&pose,m,&at,50,0,0,0)&&at);
 }
 assert(g_visual_clearance_conflicts[i]==4);
}
assert(calls==60);
}
"""
with tempfile.TemporaryDirectory() as d:
 f=Path(d)/'test.c';f.write_text(c);exe=f.with_suffix('.exe')
 subprocess.run(['gcc','-std=c99',str(f),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
print('PASS extracted station_clearance_blocks + Pixel_Mix, stub geometry, clearance and motor encoding. Six visits, 24 policy cases, 18 XY/yaw/combined comparisons, zero and inverse failure, isolated counters.')
