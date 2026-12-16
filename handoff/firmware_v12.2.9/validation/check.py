from pathlib import Path
from types import SimpleNamespace as NS
from elftools.elf.elffile import ELFFile
from intelhex import IntelHex
import ast, math, subprocess, tempfile
p=next(Path('.').glob('3.*'))
for t in ['Vehicle_Integrated','Vehicle_Offline']:
 assert '0 Error(s), 0 Warning(s)' in Path('build-'+t+'.log').read_text(errors='ignore')
 with open(t+'-v12.2.9.axf','rb') as f:
  b=Path(t+'-v12.2.9.bin').read_bytes()
  assert [(s['p_paddr'],s.data()) for s in ELFFile(f).iter_segments() if s['p_type']=='PT_LOAD' and s['p_filesz']]==[(0x8000000,b)]
  if t.endswith('Integrated'):
   h=IntelHex('Vehicle_Integrated-v12.2.9.hex')
   assert h.segments()==[(0x8000000,0x8000000+len(b))] and bytes(h.tobinarray())==b
print('PASS both builds and images')
s=p/'CHASSIS/USER'
z=(s/'stage3_cycle.inc').read_bytes().decode('latin1')
sc=(s/'source_mcu_cycle.inc').read_bytes().decode('latin1')
assert 'SC_FirstGateValid' not in sc and 'if(!SC_ObservationValid(now) || !sc_continuous || !sc_target_ready)return;' in sc
assert 'if(sc_target_color!=color)return;' in sc
c='#include <assert.h>\n#include <math.h>\n'
c+='\n'.join(x for x in (p/'USER/vehicle_parameters.h').read_bytes().decode('latin1').splitlines() if x.startswith(('#define VEHICLE_STAGE3_STANDALONE_PICK_PULSES ','#define SOURCE_LIFT_PULSES_PER_MM '))).encode('ascii','ignore').decode()
c+='\nfloat g_stage3_pick_depth=VEHICLE_STAGE3_STANDALONE_PICK_PULSES;unsigned g_stage3_task_run,g_stage3_cycle_mode;\n'
c+=z[z.index('static float S3_CarrierPickDepth'):z.index('static uint32_t S3_Config')]
c+='''int main(void){
for(int run=0;run<=2;run++)for(int m=0;m<=2;m++){
g_stage3_task_run=run;g_stage3_cycle_mode=m;
assert(fabsf(S3_CarrierPickDepth()-(11203.47f+(run?(m==1?-1400:600):0)))<.01f);
}return 0;}'''
with tempfile.TemporaryDirectory() as d:
 f=Path(d)/'z.c';f.write_text(c);exe=f.with_suffix('.exe')
 subprocess.run(['gcc',str(f),'-o',str(exe)],check=True);subprocess.run([str(exe)],check=True)
print('PASS actual C carrier depth, modes 0/1/2 and nonmission')
for f in Path('pi').glob('*.py'):compile(f.read_bytes(),str(f),'exec')
src=Path('pi/source_pickup_window.py').read_text('utf8')
fn=next(n for n in ast.walk(ast.parse(src)) if isinstance(n,ast.FunctionDef) and n.name=='observe')
exec(compile(ast.Module(body=[fn],type_ignores=[]),'observe','exec'))
count=0
for item in range(3):
 for age in (0,1.5,2.5):
  for stable in (.04,.1,.6):
   for ok in (True,False):
    obj=NS(accepted=True,consumed_sequence=1,last_sequence=2,status=dict(item=item,state=6),rotation_binding=None,revision=2,rotation=NS(progress=0,opened=False),motion_seen=False,stop_since=10-age,stable_since=None,stable_region=None,trigger=NS(history=[(10-stable,)],update=lambda *x:dict(region=1) if ok else None),_motion_clock=lambda *x:None,_precompute_next=lambda *x:None)
    result=observe(obj,{},10,1,[1])
    assert (result is not None)==ok
    if ok:assert result['first_gate']==int(stable>=.5)
    assert observe(obj,{},10,1,[1]) is None
    count+=1
print('PASS',count,'Pi observe cases with simulated trigger, plus duplicate rejection')

it=(s/'integration10_complete.inc').read_bytes().decode('latin1')
sg=(s/'startup_group.inc').read_bytes().decode('latin1')
def fn(src,name):
 i=src.index('static uint32_t '+name+'(')
 return src[i:src.index('\n}',i)+2]+'\n'
c="""#include <stdint.h>
#include <assert.h>
#define SPF_LIFT 4U
#define SPF_EXT 2U
#define S3_SYNC_PLACE_PHASE 9U
#define SOURCE_GRIP_LEAD_MM 1
#define SOURCE_LIFT_PULSES_PER_MM 400


#define S3_TASK_RELEASE_DEG 85
#define VSP_MotionDue(bit,t) 1
#define VehicleArm_Stage3LiftDepthFresh(seq,p) (assert(0),0)
#define VehicleSourceParallel_Owns() 0
#define VSP_ReleaseStoppedGroup() ((void)0)
uint32_t it_recovery_delay_active,it_recovery_delay_tick;
uint32_t it_ring_delay_active,it_ring_delay_tick,it_stage3_grip_tick,it_stage3_ring_place_sent;
uint32_t s3_module_run=1,s3_cycle_mode,s3_pending=3,s3_ring_grip_sent,s3_ring_grip_tick,stop,nowTick,phase;
uint32_t g_source_parallel_done_mask,g_source_parallel_state,g_source_parallel_sync_tick;
uint32_t g_stage3_phase,it_stage3_carry,vsp_carry_sent=1,calls,angle,finished,it_phase;
struct {uint32_t axes_mask,sequence;struct{float lift_pulses;}goal;} it_command;
struct {uint32_t state,started,done;} vsp_group;
struct {uint32_t backoff_valid,operation;} g_lift_ruler_controller;
#define VSP_StepperGroup() (&vsp_group)
#define S3_AnticipatoryOwned(p) (g_stage3_phase==(p))
#define S3_SyncPlaceOwned() 1
#define Stage3_FastTransferStopPending() stop
#define xTaskGetTickCount() nowTick
int jiazhua(int deg){calls++;angle=deg;return 1;}
void it_done(void){finished++;}
void it_fail(int n){assert(0);}
uint32_t g_dm_jog_first_fault,g_dm_jog_state,pending,g_startup_axes_state,g_it_state,g_it_cause;
uint32_t g_it_dm_stop_requested,g_dm_jog_result,g_dm_jog_stop_result,g_dm_can2_motor_state,cancelled,failed;
#define DM_CAN2_SourceTransitionPending() pending
void StartupAxes_Cancel(void){cancelled++;}
void StartupGroup_FailAt(int n,int line){assert(n==7 && line==177);failed++;}
"""
params=(p/'USER/vehicle_parameters.h').read_bytes().decode('latin1')
c+='\n'.join(l for l in (params+it+z).splitlines() if l.startswith(('#define VEHICLE_GRIP_CLOSE_DEG ', '#define S3_TASK_CLAMP_DEG ', '#define S3_TRAY_CLAMP_DEG ','#define VEHICLE_ROUGH_RECOVERY_GRIP_DELAY_', '#define VEHICLE_RING_PLACE_', '#define IT_STAGE3_RELEASE_FRAME_MS ')))+'\n'
for name in ['it_stage3_ring_grip','it_ring_release_due','it_stage3_place_released','it_stage3_ring_place']:c+=fn(it,name)
c+=fn(sg,'StartupGroup_DmStopped')
i=it.index('    if(Stage3_FastTransferStopPending()){it_fail(2U);return;}',it.index('  if(it_stage3_place_release){'))
c+='void direct(void){do{'+it[i:it.index('    break;',i)]+'}while(0);}\n'
c+="""
int main(void){
for(int mode=0;mode<3;mode++)for(int path=0;path<3;path++)for(int item=0;item<3;item++){
 s3_cycle_mode=mode;g_stage3_phase=path==0?7:path==1?9:11;it_stage3_carry=path==0;
 calls=finished=it_phase=it_ring_delay_active=it_stage3_ring_place_sent=0;
 vsp_group.started=6;vsp_group.done=4;it_command.axes_mask=6;
 g_source_parallel_sync_tick=0xffffff80u;nowTick=g_source_parallel_sync_tick;
 if(path<2){assert(it_stage3_ring_place()==2);assert(!it_ring_delay_active);}
 vsp_group.done=6;
 for(unsigned t=0;t<=620;t++){
  nowTick=g_source_parallel_sync_tick+t;
  if(path==2)direct();else assert(it_stage3_ring_place()==2);
  assert(calls==(t>=500));assert(!calls||angle==85);assert(finished==(t>=620));
 }
}
g_stage3_phase=7;it_stage3_carry=1;it_ring_delay_active=it_stage3_ring_place_sent=calls=0;
nowTick=0;assert(it_stage3_ring_place()==2);nowTick=500;stop=1;assert(!it_stage3_ring_place()&&!calls);
g_stage3_phase=19;s3_cycle_mode=1;
for(int batch=1;batch<=2;batch++)for(int item=0;item<3;item++)for(int mask=4;mask<=6;mask+=2){
 it_recovery_delay_active=0;it_command.axes_mask=mask;s3_ring_grip_sent=calls=0;g_source_parallel_done_mask=mask;
 stop=1;assert(!it_stage3_ring_grip()&&!calls);stop=0;
 for(int done=0;done<mask;done+=2){
  g_source_parallel_done_mask=done;assert(it_stage3_ring_grip()&&!calls);
 }
 assert(!it_recovery_delay_active);
 g_source_parallel_done_mask=mask;
 for(unsigned t=0;t<=501;t++){
  nowTick=0xffffff80u+t;assert(it_stage3_ring_grip());assert(calls==(t>=500));
  if(t==499){stop=1;assert(!it_stage3_ring_grip()&&!calls);stop=0;}
 }
 assert(angle==58 && s3_ring_grip_tick==(0xffffff80u+500u));
 assert(it_stage3_ring_grip()&&calls==1);
}
for(int n=0;n<1024;n++){
 g_dm_jog_state=n&1?8:7;pending=n&2;g_dm_jog_first_fault=n&4;
 g_it_dm_stop_requested=n&8;g_dm_jog_stop_result=n&16?1:2;g_dm_can2_motor_state=!(n&32);
 g_dm_jog_result=n&64?2:3;g_startup_axes_state=n&128?4:2;g_it_state=n&256?9:1;g_it_cause=n&512;
 failed=cancelled=0;unsigned r=StartupGroup_DmStopped(177);
 assert(r==!!((n&4)||((n&1)&&!(n&2))));
 assert(cancelled==(n==1017));assert(failed+cancelled==r);
}
}
"""
with tempfile.TemporaryDirectory() as d:
 f=Path(d)/'actions.c';f.write_text(c,encoding='latin1');exe=f.with_suffix('.exe')
 subprocess.run(['gcc','-std=c99',str(f),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True,timeout=10)
print('PASS extracted C: 27 ring timing cases, tick wrap, 499/500/619/620, stop, lift only and lift+extension recovery, 1024 DM combinations')

assert 'it_recovery_delay_active=0U;' in it
assert '#define VEHICLE_PICKUP_CLAMP_TO_LIFT_MS 100U' in params
assert '>=VEHICLE_PICKUP_CLAMP_TO_LIFT_MS' in z
print('PASS recovery 2 batches x 3 items x 2 axis masks, stop and tick wrap, clamp dwell 100ms source check')
