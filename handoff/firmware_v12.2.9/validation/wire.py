from pathlib import Path
import sys,tempfile,subprocess
sys.path.insert(0,'pi')
from route9 import packet
root=next(Path().glob('3.*'))/'CHASSIS/USER'
def part(f,start,end):
 s=(root/f).read_text('latin1')
 return s[s.index(start):s.index(end,s.index(start))]
c="""#include <stdint.h>
#include <assert.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#define APP_ZONE2_ROUGH 2
#define APP_ZONE2_STORAGE_BASE 3
#define APP_ZONE2_STORAGE_STACK 4
typedef struct {unsigned ticket,kind;} AppZone2Station;
struct {AppZone2Station station;} s_mission={{6,4}};
uint32_t s_station_incoming,pixel_started=1,expired;
float s_live_map_heading_deg;
int pixel_due(unsigned now){return expired;}
int station_observation_fresh(unsigned stamp,unsigned now){return now-stamp<=500;}
char s3_input[256];
unsigned s3_used,s3_module_run=6,g_stage3_state=2,g_stage3_run=6,g_stage3_pose=24,s3_valid,s3_seq,s3_rx_tick,s3_age;
unsigned g_stage3_rx_bad,g_stage3_rx,g_stage3_error_yaw_mdeg,g_stage3_vision_quality_present,g_stage3_vision_reason,v9_cancel;
int AppZone2_StationRead(AppZone2Station *s){*s=s_mission.station;return 1;}
void S3_Pose(void){g_stage3_pose++;}
"""
c+=part('app_zone2.h','#define APP_ZONE2_XY_VISION_AGE_MS','/* Key task')
c+=part('v9.h','typedef struct','extern V9Speed')
c+='V9Speed obs;void Pixel_Publish(V9Speed s,unsigned now){obs=s;}\n'
c+=part('source_mcu_cycle.inc','static uint16_t SC_Crc','static uint32_t SC_VisionFresh')
c+=part('source_mcu_cycle.inc','static float Pixel_Axis','static void Pixel_Publish')
c+=part('ring102.inc','static struct','static float RingHeadingError')
c+=part('v9_speed.inc','static void V9_PixelLine','/* O92')
c+='int main(void){\n'
def send(seq,stage,check,x=0,pose=25,yaw=0,age=45,valid=1,mode=4):
 global c
 tag='OX2' if stage else 'OX1'
 line=packet(tag,6,pose,seq,valid,965000+x,540000,965000,540000,3,4,mode,age,*([stage,yaw] if stage else [])).decode().strip()
 c+='strcpy(s3_input,"'+line+'");s3_used=strlen(s3_input);V9_PixelLine(1000);assert('+check+');\n'
send(1,0,'!g_stage3_rx',pose=24)
send(2,2,'!obs.valid && !obs.lock && g_stage3_pose==25',pose=24)
send(3,1,'obs.valid==2 && !obs.lock && obs.vx!=0',15001)
send(4,1,'obs.valid==2 && !obs.lock && obs.vx==0 && ring_ref.confirmed',15000,yaw=-1000)
send(5,2,'obs.valid==2 && !obs.lock',10001)
send(6,2,'obs.valid==1 && obs.lock',10000)
send(7,2,'!obs.valid && !obs.lock',age=501)
send(8,2,'!obs.valid && !obs.lock',valid=0)
send(9,1,'!ring_ref.confirmed && !obs.lock',yaw=1001)
send(10,2,'!obs.valid && g_stage3_pose==26')
c+='expired=1;'
send(11,1,'!obs.valid && !obs.lock',pose=26)
c+='return 0;}'
with tempfile.TemporaryDirectory() as d:
 f=Path(d)/'receive.c';f.write_text(c,encoding='latin1')
 exe=f.with_suffix('.exe')
 subprocess.run(['gcc','-std=c99',str(f),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS live C parser/CRC/decoder/ring state with stub station and clock: legacy OX1 ignored, fine without row rejected, 15/10px, 1deg, stale, missing, expired')
