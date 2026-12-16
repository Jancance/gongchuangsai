from pathlib import Path
import subprocess,tempfile,hashlib,json,struct
from elftools.elf.elffile import ELFFile
d=Path(__file__).resolve().parent
p=next(d.glob('3.*'))
def read(version,name):
 return (d.with_name('firmware_v11.1.'+str(version))/p.name/'CHASSIS/USER'/name).read_bytes()
def fn(raw,name):
 start=raw.index(b'static uint32_t '+name.encode()+b'(')
 return raw[start:raw.index(b'\n}',start)+2]
i='integration10_complete.inc';s='stage3_cycle.inc';v='vehicle_source_parallel.inc'
for file,names in [(i,['it_stage3_tray_grip','it_stage3_at_target','it_stage3_ring_grip','it_stage3_slot_release']),(s,['S3_FirstRecoveryGrip'])]:
 for name in names: assert fn(read(8,file),name)==fn(read(5,file),name),name
for ver in [5,8]:
 a=read(ver,s);t=a[a.index(b'  case 19U:\r\n   s3_ring_grip_sent='):]
 if ver==5:base=t
 else:assert t==base
assert b'ROUGH_RECOVERY_PREGRIP' not in read(8,'../../USER/vehicle_parameters.h')
assert b'S3_RoughPregripDue' not in read(8,s)+read(8,i)
assert b'!S3_FirstRecoveryGrip() && !s3_ring_grip_sent' in read(8,i)
print('PASS V11.1.5 grip, first recovery, stage 19/20, return release and feedback checks byte comparison')
log=d.parents[1]/'tmp/run-20261216-092516-766411.jsonl'
with log.open() as f:
 for line in f:
  r=json.loads(line);a=r.get('g_source_parallel_poll_first','')
  if a.startswith('01'):break
data=struct.unpack('<20I3f8s',bytes.fromhex(a))
assert data[4:8]==(5,4,5,7)
src="""#include <stdint.h>
#include <math.h>
#include <assert.h>
#define SPF_LIFT 4
#define SPF_EXT 2
#define SPF_CMD_PICK 3
#define SPF_CMD_TRANSFER 5
typedef struct {unsigned kind,lift_limit_pulses,carrier_yaw_arrival;struct {float lift_pulses,extension_mm;} goal;} SPF_Command;
typedef struct {SPF_Command command;} SPF_Group;
typedef struct {float before,current,goal;} VSP_Axis;
"""
h=read(8,'../../USER/vehicle_parameters.h')+read(8,'source_parallel_flow.h')
for name in 'SPF_SOURCE_TASK_MAX_LIFT_PULSES SOURCE_PICK_PULSES SOURCE_RETURN_PULSES SOURCE_LIFT_PULSES_PER_MM SOURCE_LIFT_MOVING_CORRIDOR_MM SOURCE_LIFT_MOVING_CORRIDOR_DEG SOURCE_RETURN_START_DOWN_MM SOURCE_PICK_LIFT_OVERSHOOT_MM SOURCE_PICK_LIFT_OVERSHOOT_DEG'.split():
 src+=next(l for l in h.decode('latin1').splitlines() if l.startswith('#define '+name+' ')).split('/*')[0]+'\n'
for name in ['VSP_SourceReturnProfile','VSP_PickZAcceptHeight','VSP_ZDescending','VSP_PositionWindow']:
 src+=fn(read(8,v),name).decode('latin1')+'\n'
src+=fn(read(7,v),'VSP_PositionWindow').decode('latin1').replace('VSP_PositionWindow','OldWindow')+'\n'
src+="""
int main(void){
 SPF_Group g={{5,35700,1,{600,0}}},snapshot=g;
 float c=SOURCE_LIFT_MOVING_CORRIDOR_DEG;
 VSP_Axis z={%f,%f,%f};
 assert(c==90 && SOURCE_RETURN_START_DOWN_MM==10);
 if(VEHICLE_LIFT_DOWN_SIGN>0){
  assert(!OldWindow(&g,&z,4,c)&&VSP_PositionWindow(&g,&z,4,c));
 }
 for(int j=-120;j<=1200;j++){
  float sign=VEHICLE_LIFT_DOWN_SIGN;
  z.before=4000*sign;z.goal=100*sign;z.current=z.before+sign*(j*.45f);
  assert(VSP_PositionWindow(&snapshot,&z,4,c)==(j<=1000));
  assert(VSP_PositionWindow(&g,&z,2,c)==OldWindow(&g,&z,2,c));
  SPF_Group other=g;other.command.carrier_yaw_arrival=0;
  assert(VSP_PositionWindow(&other,&z,4,c)==OldWindow(&other,&z,4,c));
  other=g;other.command.lift_limit_pulses=0;
  assert(VSP_PositionWindow(&other,&z,4,c)==OldWindow(&other,&z,4,c));
  z.current=z.goal-sign*(j*.45f);
  assert(VSP_PositionWindow(&g,&z,4,c)==(j<=200));
  z.before=100*sign;z.goal=4000*sign;z.current=z.goal+sign*(j*.45f);
  assert(VSP_PositionWindow(&g,&z,4,c)==OldWindow(&g,&z,4,c));
  other=g;other.command.kind=3;other.command.goal.lift_pulses=35700;
  assert(VSP_PositionWindow(&other,&z,4,c)==OldWindow(&other,&z,4,c));
 }
 return 0;
}
"""%data[20:23]
with tempfile.TemporaryDirectory(dir=d) as td:
 c=Path(td)/'scope.c';c.write_bytes(src.encode('latin1'))
 for sign in [1,-1]:
  subprocess.run(['gcc','-DVEHICLE_LIFT_DOWN_SIGN='+str(sign),str(c),'-o',str(c.with_suffix('.exe')),'-lm'],check=True)
  subprocess.run([str(c.with_suffix('.exe'))],check=True)
print('PASS real first fault replay and C limits, both signs, return origin +/- direction, target, X, other transfers and descent')
for target in ('Vehicle_Integrated','Vehicle_Offline'):
 assert '0 Error(s), 0 Warning(s)' in (d/f'build-{target}.log').read_text(errors='replace')
 b=(d/f'{target}-v11.1.8.bin').read_bytes()
 with (d/f'{target}-v11.1.8.axf').open('rb') as f:
  elf=ELFFile(f)
  ranges=[(s['p_paddr']-0x08000000,s.data()) for s in elf.iter_segments() if s['p_type']=='PT_LOAD' and s['p_filesz']]
  assert min(i for i,x in ranges)==0 and max(i+len(x) for i,x in ranges)==len(b)
  assert all(b[i:i+len(x)]==x for i,x in ranges)
 print(target,len(b),hashlib.sha256(b).hexdigest())

