from pathlib import Path
import re,sys,tempfile,subprocess
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pi'))
from source_fast_cycle_view_20261115 import source_aligned,alignment_wire
from mcu_cycle_protocol import observation,gated_observation
from route9 import packet
u=next(Path('.').glob('3.*'))/'CHASSIS/USER'
def read(name):return (u/name).read_text(encoding='latin1')
def cut(s,a,b):return s[s.index(a):s.index(b,s.index(a))]
src=read('source_mcu_cycle.inc')
gate=re.search(r'if\((g_source_cycle_error_milli_mm<=10000U)\)',src)[1]
c="""
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#define APP_ZONE2_SOURCE_XY_VISION_AGE_MS 200
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
typedef struct {unsigned ticket,kind;} AppZone2Station;
static unsigned mode;
static int AppZone2_StationRead(AppZone2Station *s){s->ticket=1;s->kind=mode;return 1;}
static char sc_input[256],s3_input[192];
static unsigned sc_used,sc_frame,sc_valid,sc_pixel_milli,sc_rx_tick,sc_frame_age,sc_continuous,sc_target_ready,sc_target_color,sc_gate,sc_stable_ms,sc_stop_age,sc_rotation_mdeg,sc_colors[3],sc_bound_batch=1;
static unsigned g_source_cycle_run=1,g_source_cycle_pose=2,g_source_cycle_state=2,g_source_cycle_rx_bad,g_source_cycle_rx,g_source_cycle_start_delay_ms[3],g_source_cycle_error_milli_mm,g_vis_mat_left,g_vis_mat_right,g_vis_mat_down,g_vis_mat_cycle,g_vis_mat_tick,g_vis_material_valid;
static int g_source_cycle_right_milli_mm,g_source_cycle_forward_milli_mm;
static unsigned s3_used,s3_module_run=1,g_stage3_state=2,g_stage3_run=1,g_stage3_pose=2,s3_seq,s3_rx_tick,s3_age,s3_valid,v9_cancel,g_stage3_rx_bad,g_stage3_rx,g_stage3_vision_quality_present,g_stage3_vision_reason;
static int g_stage3_error_yaw_mdeg;
"""
c+=cut(src,'static uint16_t SC_Crc','#if APP_ZONE2_MISSION_ENABLE')+cut(src,'static uint32_t SC_ObservationValid','static uint32_t SourceCycle_SharedByte')
c+=cut(read('v9.h'),'typedef struct','extern V9Speed')+'static V9Speed v9_observation;\n'+read('v9_speed.inc')
c+="""
int main(int argc,char**argv){
 mode=atoi(argv[1]);
 if(mode==1){
  strcpy(sc_input,argv[2]);sc_used=strlen(sc_input);SC_Line(1000);
  printf("%u %u %u",SC_ObservationValid(1000),SC_ObservationValid(1000)&&("""+gate+"""),sc_target_ready);
 }else{
  strcpy(s3_input,argv[2]);s3_used=strlen(s3_input);V9_Line(1000);
  printf("%u %u",s3_valid,v9_observation.lock);
 }
}
"""
with tempfile.TemporaryDirectory() as td:
 f=Path(td)/'wire.c';f.write_text(c,encoding='latin1');exe=f.with_suffix('.exe')
 subprocess.run(['gcc','-std=c99',str(f),'-o',str(exe)],check=True)
 def check(mode,w,exp):
  r=subprocess.check_output([str(exe),str(mode),w.strip().decode()]).decode()
  assert r==exp,(r,exp,w)
 profile={'reference_center_px':(500.,600.)}
 for x,y,d,expected in [(3,4,5,1),(4,4,4,1),(0,5.001,1,1),(0,0,5.001,1),(20,15,10,1),(0,0,10.001,0),(0,0,0,1)]:
  b={'center_px':(500+x,600+y),'error_norm_mm':d}
  assert source_aligned(b,profile)==bool(expected)
  w=observation(1,2,3,True,-d,0,d,False,[0]*3,200)
  check(1,alignment_wire(w,b,profile,True),f'1 {expected} 0')
  check(1,w,'0 0 0')
  w=gated_observation(1,2,3,True,[1,2,3],100,1,[8,7,6],1,2,3,4,alignment=(-d,0,d))
  check(1,alignment_wire(w,b,profile,True),f'1 {expected} 1')
 for mode in [2,3,4]:
  limit=500 if mode==4 else 160
  for age,mm,angle,n,vx,ok in [(limit,10000,1000,3,0,1),(limit+1,0,0,3,0,0),(20,10001,0,3,0,0),(20,10000,-1001,3,0,0),(20,0,0,2,0,0),(20,0,0,3,1,0)]:
   w=packet('O92',1,2,3,1,mode,age,8888,-9000,angle,vx,0,0,1,1,0,mm,n)
   check(mode,w,'1 1' if ok else '0 0')
   check(mode,w.replace(b'8888',b'9888'),'0 0')
print('PASS Python OA1 OA3 O92 to production C parsers, CRC, ages, boundaries, motion, counts, legacy source rejection')
