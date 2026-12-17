from pathlib import Path
import re, subprocess, tempfile
root=Path(__file__).resolve().parents[2]
u=root/'CHASSIS/USER'
rd=(u/'region_dispatch.inc').read_text(encoding='utf8')
it=(u/'integration10_complete.inc').read_text(encoding='utf8')
h=(root/'USER/vehicle_parameters.h').read_bytes().decode('latin1')
defs='\n'.join(re.search(r'^#define '+name+r'\s+[^/\n]+',h,re.M)[0] for name in ['STARTUP_EXTENSION_EXTEND_SIGN','VEHICLE_EXTENSION_PULSES_PER_MM','SOURCE_EXTENSION_ZERO_DONE_DEG'])
helper=rd[rd.index('static float RM_ObservationZeroTolerance'):rd.index('uint32_t RegionDispatch_ObservationReady')]
decision=it[it.index('    const float turn_x_delta='):it.index('    if((touchdown &&')]
assert 'fabsf(turn_x_delta)>turn_extension_zero_tolerance_deg' in it
assert 'SOURCE_EXTENSION_DONE_DEG:RM_ObservationZeroTolerance(delta_deg)' in rd
src=defs+'''
#define APP_ZONE2_MISSION_ENABLE 1
#define REGION_MODULE_ROUGH 1
static struct {int module;} rm_task;
static int g_chassis_auto_active,g_startup_extension_feedback_valid,g_extension_home_reference_valid;
static float g_startup_extension_current_deg,g_extension_home_reference_deg;
#define RegionDispatch_StoppedObservationOwned() owned
'''+helper+'''
static int test(int rough,int active,int valid,int owned,int stage3_scope,float x){
 int request=3;
 rm_task.module=rough;
 g_chassis_auto_active=active;
 g_startup_extension_feedback_valid=valid;
 g_extension_home_reference_valid=1;
 g_startup_extension_current_deg=x;
 g_extension_home_reference_deg=0;
'''+decision+'''
 return (__builtin_fabsf(turn_x_delta)<=turn_extension_zero_tolerance_deg)
      + 2*(__builtin_fabsf(x)<=RM_ObservationZeroTolerance(x));
}
'''
expected=[]
for args,lo,hi in [('1,0,1,1,0',21.29625,21.29625),('0,0,1,1,0',17.75,17.75),('1,1,1,0,1',17.75,17.75),('1,0,0,1,0',17.75,17.75),('1,0,1,0,0',2,21.29625)]:
 for x in [-21.31,-21.29,-19.41,-19.25,-17.75,0.0,17.75,17.76,19.25]:
  src+=f'int probe{len(expected)}(void){{return test({args},{x}f);}}\n'
  expected.append(int(-lo<=x<=min(lo,17.75))+2*int(-hi<=x<=17.75))
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'case.c'
 p.write_text(src,encoding='ascii')
 subprocess.run(['D:/Keil_v5/ARM/ARMCLANG/bin/armclang.exe','--target=arm-arm-none-eabi','-mcpu=cortex-m4','-O3','-S',str(p),'-o',str(p.with_suffix('.s'))],check=True)
 asm=p.with_suffix('.s').read_text()
 for i,v in enumerate(expected):
  body=asm.split(f'probe{i}:')[1].split('bx')[0]
  assert re.search(r'movs?\s+r0, #'+str(v)+r'\b',body),(i,v,body[:200])
print('PASS 45 ArmClang constant-fold cases, extracted X predicates, ownership stubbed')
