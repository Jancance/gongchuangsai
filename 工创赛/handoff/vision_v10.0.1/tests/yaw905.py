from pathlib import Path
import tempfile,subprocess
u=next(Path('.').glob('3.*'))/'CHASSIS/USER'
def read(n):return (u/n).read_text(encoding='latin1')
def cut(s,a,b):return s[s.index(a):s.index(b,s.index(a))]
z=read('app_zone2.c');o=read('app_odometry.c');c=read('chassis_odometry.c')
test="""
#include <stdint.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include <float.h>
#include <string.h>
#define APP_ZONE2_NAV_MOTION_ENABLE 1
#define App_HeadingFrameAge(h,n,k) age
"""
test+=cut(read('chassis_odometry.h'),'#define ODOM_HISTORY','void ChassisOdometry_Init')
test+=cut(c,'static uint32_t finite_value','static ChassisOdomPoint latest')+cut(c,'void ChassisOdometry_Init','void ChassisOdometry_Invalidate')
test+="""
int main(void){
 struct {float yaw_deg; int healthy;} heading,live,*source=&live;
 struct {int hwt;}v9_observation;
 struct {float nominal_yaw;}s_station_body;
 struct {int visual_heading;float visual_offset_deg;}s_station_fixed,s_map_anchor,a;
 ChassisOdometry s_map_odometry;
 int cases=0;
 for(int k=0;k<4;k++)for(int flag=0;flag<4;flag++)
 for(int i=-180;i<=180;i++)for(int delta=-3;delta<=3;delta++){
  int cell=k==0?14:k==1?10:22;
  s_station_body.nominal_yaw=k==0?90:k==1?-90:180;
  heading.yaw_deg=i;heading.healthy=flag!=2;live.yaw_deg=wrap(i+delta);
  v9_observation.hwt=flag==1;unsigned age=flag==3?120:10;
  s_map_odometry.heading_offset=37;
"""
test+=cut(z,'  s_station_fixed.visual_heading=','  s_station_fixed.aligned=')
test+="""
  unsigned visual_heading=s_station_fixed.visual_heading;
  float visual_offset_deg=s_station_fixed.visual_offset_deg;
"""
test+=cut(o,'  s_map_anchor.visual_heading=','  s_map_anchor.request_ms=')
test+="""
  a=s_map_anchor;
  assert(a.visual_heading==(k!=0&&flag==0));
  float result;
  {
    float heading;
"""
test+=cut(o,' heading=remainderf(source->yaw_deg+',' if(!ChassisOdometry_SetPose')
test+="""
    result=heading;
  }
  assert(ChassisOdometry_SetPose(&s_map_odometry,300,1200,result,live.yaw_deg));
  float expected=k!=0&&flag==0?s_station_body.nominal_yaw+delta:live.yaw_deg+37;
  assert(fabsf(wrap(s_map_odometry.status.heading_deg-expected))<.001);
  assert(fabsf(wrap(live.yaw_deg+s_map_odometry.heading_offset-expected))<.001);
  cases++;
 }
 printf("PASS %d C cases: raw, rough, storage base/stack, stale/unhealthy HWT, HWT-only, delayed yaw, wrap\\n",cases);
}
"""
assert z.count('s_station_fixed.visual_heading,s_station_fixed.visual_offset_deg);')==2
with tempfile.TemporaryDirectory() as td:
 f=Path(td)/'yaw.c';f.write_text(test,encoding='latin1');exe=f.with_suffix('.exe')
 subprocess.run(['gcc','-std=c99',str(f),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
