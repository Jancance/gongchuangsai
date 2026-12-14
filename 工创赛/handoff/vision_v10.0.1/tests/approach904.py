from pathlib import Path
import re,tempfile,subprocess
u=next(Path('.').glob('3.*'))/'CHASSIS/USER'
a=(u/'app_zone2.c').read_text(encoding='latin1')
p=(u/'../../USER/vehicle_parameters.h').read_text(encoding='latin1')
c="""
#include <math.h>
#include <stdint.h>
#include <assert.h>
#define APP_ZONE2_RADAR_NAV_ENABLE 1
#define ZONE2_FAULT_STATION 1
#define ZONE2_DEG_TO_RAD .017453292f
#define fail(x) assert(0)
typedef struct{float x,y;} FusionMotionVector;
typedef struct{struct{float x_mm,y_mm;} position;float heading_deg;} FusionObservation;
typedef struct{unsigned kind;struct{struct{float start_rad;} turn;}data;} Zone2MotionSpan;
struct{unsigned leg,qr_returning;struct{unsigned completed_legs;}route;}s_schedule;
struct{unsigned section_count;struct{unsigned duration_ms,first_span;}sections[2];Zone2MotionSpan spans[2];}s_trajectory;
unsigned s_section,s_station_incoming,g_station_turn_started_ms,g_zone2_preparation_ms,g_zone2_approach_ms,g_station_prepare_publish_ms,code,called;
float g_zone2_station_remaining_mm,g_station_prepare_publish_remaining_mm;
#define Zone2MotionReference_Sample(t,l,d,o) ((o)->x=(o)->y=0,1)
#define scan_has_code() code
static unsigned offer_station(unsigned t,const FusionObservation*p,unsigned i,unsigned early){
 assert(early==1&&!called);called=i;s_station_incoming=1;return 1;
}
"""
c+=re.search(r'#define VEHICLE_STATION_PREPARE_DISTANCE_MM .*',p)[0]+'\n'
start=a.index('static uint32_t approach_service(const FusionObservation *pose,uint32_t now)\n{')
c+=a[start:a.index('\n}',start)+2]
c+="""
int main(void){
 FusionObservation p={{400,0},0};
 s_trajectory.section_count=2;s_trajectory.sections[1].first_span=1;s_trajectory.spans[1].kind=2;
 for(unsigned i=0;i<=7;i++)for(unsigned q=0;q<2;q++)for(unsigned k=0;k<2;k++)
 for(unsigned j=0;j<2;j++)for(unsigned d=399;d<=401;d++){
  s_schedule.leg=i;s_schedule.route.completed_legs=i?1:2;
  s_schedule.qr_returning=q;code=k;s_section=j;called=0;s_station_incoming=0;p.position.x_mm=d;
  assert(!approach_service(&p,1));assert(!approach_service(&p,2));
  assert(called==((i<=6&&!q&&k&&j&&d<=400)?(i?i:1):0));
 }
}
"""
with tempfile.TemporaryDirectory() as td:
 f=Path(td)/'trigger.c';f.write_text(c);exe=f.with_suffix('.exe')
 subprocess.run(['gcc','-std=c99',str(f),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
assert 'g_zone2_phase==ZONE2_STATION_WAIT && !s_station_incoming' in a
assert 'RegionDispatch_StationStopped(s_mission.station.ticket)' in a
print('PASS actual approach_service 192 scenarios: combined QR/source, all six stations, QR return, code, turns, 399/400/401 mm, no duplicate offer; mocked path and tickets')
