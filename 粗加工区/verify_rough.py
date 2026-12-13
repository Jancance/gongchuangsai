"""Exercise linked ARM code, with hardware operations stubbed. No probe access."""
from pathlib import Path
import struct,sys
base=Path(__file__).resolve().parent
sys.path[:0]=[str(base.parent/'工创赛/tmp'/d) for d in ['position_alignment_deps','turn_probe_deps']]
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_CODE
from unicorn.arm_const import *
from elftools.elf.elffile import ELFFile
u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
for addr,size in [(0x8000000,0x100000),(0x10000000,65536),(0x20000000,0x20000)]:
 u.mem_map(addr,size)
with (base/'Objects/Vehicle_Integrated/Vehicle_Integrated.axf').open('rb') as f:
 elf=ELFFile(f)
 sym={s.name:int(s['st_value']) for s in elf.get_section_by_name('.symtab').iter_symbols()}
 for section in elf.iter_sections():
  if section['sh_flags']&2 and 0x08000000<=section['sh_addr']<0x08100000 and section['sh_type']!='SHT_NOBITS':
   u.mem_write(section['sh_addr'],section.data())
u.reg_write(UC_ARM_REG_C1_C0_2,0xf00000)
u.reg_write(UC_ARM_REG_FPEXC,0x40000000)
def setv(**k):
 for n,v in k.items():
  u.mem_write(sym[n],struct.pack('<f' if isinstance(v,float) else '<I',v))
def val(n):
 return int.from_bytes(u.mem_read(sym[n],4),'little')
def call(n,t=1000):
 u.reg_write(UC_ARM_REG_SP,0x2001fff0)
 u.reg_write(UC_ARM_REG_LR,0x080ffff1)
 u.reg_write(UC_ARM_REG_R0,t)
 try:u.emu_start(sym[n]|1,0x080ffff0,count=100000)
 except Exception:
  print(n,hex(u.reg_read(UC_ARM_REG_PC)));raise
 assert u.reg_read(UC_ARM_REG_PC)==0x080ffff0,n
 return u.reg_read(UC_ARM_REG_R0)
mock={}
def intercept(u,pc,size,data):
 fn=mock[pc]
 if fn is None:return
 result=fn() if callable(fn) else fn
 u.reg_write(UC_ARM_REG_R0,result)
 u.reg_write(UC_ARM_REG_PC,u.reg_read(UC_ARM_REG_LR))
def stub(n,v):
 addr=sym[n]&~1
 if addr not in mock:u.hook_add(UC_HOOK_CODE,intercept,begin=addr,end=addr)
 mock[addr]=v
# The firmware's scatter loader is not executed. Seed RAM fixtures explicitly.
setv(g_stage3_pose=7,g_stage3_right_um=1000,g_stage3_forward_um=1500,g_stage3_error_yaw_mdeg=250)
for i,want in [(1,0),(2,0),(2,0),(3,1),(5,0),(6,0),(7,1)]:
 setv(s3_seq=i)
 assert call('RoughStable',100*i)==want
setv(s3_seq=8,g_stage3_right_um=4000)
assert not call('RoughStable',800)
print('PASS vision freshness, repeat, sequence gap, jump')
for n,v in [('S3_Config',1),('S3_Teach',0),('S3_ReadActual',0),('it_at_top',1),
 ('Stage3_FastTransferStopPending',0),('S3_MapConfirm',1),('S3_TrayGripElapsed',1),
 ('S3_PrefetchNextTray',1),('S3_SafeTopPulses',0),('xTaskGetTickCount',1000)]:
 stub(n,v)
setv(g_region_dispatch_area=3,g_stage3_state=5,g_stage3_run=1,g_stage3_locked_run=1,
 s3_cycle_mode=1,s3_module_run=1,s3_round_trip=1,s3_count=3,g_low_wheel_hold_ready=1,
 s3_locked_top_scale=10,g_it_state=2,s3_tray_grip_sent=1)
u.mem_write(sym['g_lift_ruler_controller']+160,struct.pack('<I',10))
u.mem_write(sym['s3_positions'],struct.pack('<3I',2,1,3))
def phase(p):
 actual=val('g_stage3_phase')
 assert actual==p,(actual,p,val('g_stage3_state'),val('g_stage3_fault'))
def done():
 setv(g_it_action=val('g_it_request'),g_it_request=0,g_it_state=2)
 call('Stage3_Service')
for i in range(3):
 setv(g_stage3_phase=7,s3_pending=0,g_it_request=0,it_stage3_ring_place_sent=0)
 call('Stage3_Service')
 assert val('g_it_request')==3 and val('g_rough_state')==0
 setv(it_stage3_ring_place_sent=1)
 done();phase(12)
 assert val('g_it_axes')==6 and val('g_it_request')==3
 done();phase(30);call('Stage3_Service')
 phase(0 if i<2 else 17)
 assert val('g_stage3_placed_count')==i+1 and not val('g_stage3_recovered_count')
for row in range(3):
 times=struct.unpack('<11I',u.mem_read(sym['g_rough_time']+44*row,44))
 assert times[4]==times[9]==times[10]==1000 and not times[6]
print('PASS three automatic ring placements and per-item timestamps')

# Use sequential rotation for this transition test, plant feedback is mocked.
stub('S3_FirstRecoveryTransfer',0)
stub('VehicleSourceParallel_Owns',1)
u.mem_write(sym['s3_recovery_depth'],struct.pack('<3f',*[65495.0156]*3))
for i in range(3):
 phase(17);call('Stage3_Service')
 assert val('g_it_request')==3 and val('g_it_axes')==1
 done()
 if i==0:
  phase(18);done()
 if i and not val('g_it_request'):
  phase(19);call('Stage3_Service')
 phase(19)
 assert val('g_it_request')==3 and val('g_it_axes')==(4 if i==0 else 6)
 # Verify IT3 admission uses the same ring rule as the queued recovery command.
 assert call('S3_SyncPlaceOwned')==int(i!=0)
 if i:
  setv(g_low_wheel_hold_ready=0)
  assert call('S3_SyncPlaceOwned')==0
  setv(g_low_wheel_hold_ready=1,g_stage3_fault=6)
  assert call('S3_SyncPlaceOwned')==0
  setv(g_stage3_fault=0)
 assert abs(struct.unpack('<f',u.mem_read(sym['g_it_lift_pulses'],4))[0]-65495.0156)<.004
 setv(s3_ring_grip_sent=1,s3_ring_grip_tick=0)
 done();phase(21);call('Stage3_Service')
 assert val('g_it_request')==3 and val('g_it_axes')==7
 done();phase(28);call('Stage3_Service')
 assert val('g_stage3_recovered_count')==i+1
call('Stage3_Service');phase(34);call('Stage3_Service');done();phase(35);done();phase(36)
assert val('g_stage3_state')==6 and val('g_stage3_fast_timing_mask')&4
print('PASS three ring pickups, carrier returns, and stow')

# Execute the real manual state machine. Stub only plant and driver interactions.
for n in ['RoughTeachSide','RoughTop','it_platform','it_dm_fresh','SingleTeach_ReferencesReady',
          'StartupAxes_Holding','RoughFlags','VSP_Query','RoughControl','RoughSync']:
 stub(n,1)
for n in ['SourceBodyStep_Busy','VehicleSourceParallel_Owns','StartupAxes_SetExtensionHoldTarget']:
 stub(n,0)
def sample():
 u.mem_write(u.reg_read(UC_ARM_REG_R0),struct.pack('<5fI',220.,1430.,6930.,40.,61600.,1000))
 return 1
stub('RoughSample',sample)
def step(cmd,want):
 setv(g_rough_request=cmd)
 call('RoughService')
 assert val('g_rough_state')==want,(cmd,want,val('g_rough_state'),val('g_rough_fault'))
def begin():
 setv(g_stage3_state=5,g_stage3_phase=11,g_stage3_item=1,g_rough_state=1,
      g_rough_fault=0,g_stage3_fault=0,g_it_request=0,g_can_guard_ready=1,
      g_vm_test_request=1,g_dm_posvel_holding=1,g_dm_can2_motor_state=1,
      g_dm_jog_state=7,g_dm_can2_state=4,g_dm_jog_stop_result=0)
 step(4,1);step(1,2)
 setv(g_dm_jog_state=8,g_dm_jog_result=2,g_dm_jog_stop_result=1,
      g_dm_posvel_holding=0,g_dm_can2_motor_state=0)
 step(0,3)
def frame(cmd,want):
 setv(g_dm_can2_read_cycle=val('g_dm_can2_read_cycle')+1)
 step(cmd,want)
def capture():
 begin()
 frame(2,4);step(0,4)
 frame(0,4);frame(0,4);frame(0,5)
 frame(4,5);frame(3,6);frame(0,6);frame(0,6)
capture();frame(0,7)
assert val('g_dm_jog_request')==7
setv(g_dm_jog_state=7,g_dm_posvel_holding=1,g_dm_can2_motor_state=1)
step(4,8);step(0,8);step(4,0)
capture();stub('RoughSync',0);frame(0,9)
assert val('g_rough_fault')==10 and val('g_dm_jog_request')==3
stub('RoughSync',1)
begin();step(9,9)
begin();setv(g_low_wheel_hold_ready=0);step(0,9)
print('PASS support, capture, fresh read cycles, restore, hands clear, target mismatch, stop, wheel loss')


# The old trace reached the estimate while the Z axis was still short.
stub('S3_AnticipatoryOwned',1)
stub('Stage3_FastTransferStopPending',0)
stub('SingleTeach_ReferencesReady',1)
clamps=[]
def clamp():
 clamps.append((u.reg_read(UC_ARM_REG_S0),u.reg_read(UC_ARM_REG_R0)))
 return 1
stub('jiazhua',clamp)
u.mem_write(sym['it_command']+16,struct.pack('<I',4))
setv(s3_pending=3,s3_module_run=1,s3_cycle_mode=1,s3_tray_grip_sent=0,
     g_source_parallel_started_mask=4,g_source_parallel_done_mask=0,g_stage3_item=0)
trace=sym['g_rough_tray_pick_ticks']
u.mem_write(trace,struct.pack('<4I',400,600,900,0))
assert call('it_stage3_tray_grip')==2 and not clamps
assert struct.unpack('<4I',u.mem_read(trace,16))==(400,600,900,0)
setv(g_source_parallel_done_mask=4)
assert call('it_stage3_tray_grip')==1 and len(clamps)==1
assert struct.unpack('<4I',u.mem_read(trace,16))==(400,600,900,val('s3_tray_grip_tick'))
assert val('s3_tray_grip_tick')!=0
assert call('it_stage3_tray_grip')==1 and len(clamps)==1
print('PASS rough tray clamp waits for Z feedback and fires once')

# Verify commanded grip angles and the measured-depth profile.
def f32(bits):
 return struct.unpack('<f',struct.pack('<I',bits))[0]
assert 113.0 in [f32(bits) for bits in clamps[-1]],clamps[-1]
stub('VSP_MotionDue',1)
for mode,angle,depth in [(0,113.0,11803.4697),(1,113.0,11803.4697),(2,113.0,11803.4697)]:
 setv(s3_cycle_mode=mode,s3_tray_grip_sent=0,g_stage3_cycle_mode=mode,
      g_stage3_task_run=1,g_stage3_pick_depth=11203.47)
 assert call('it_stage3_tray_grip')==1
 assert angle in [f32(bits) for bits in clamps[-1]],clamps[-1]
 raw=call('S3_CarrierPickDepth')
 assert any(abs(f32(bits)-depth)<.001 for bits in [raw,u.reg_read(UC_ARM_REG_S0)])
print('PASS rough/storage/stack tray 113 deg and 11803.4697 pulses')


# Rough targets are absolute; the center of other modes still uses its offsets.
presets=(64500.019,60795.023785,65375.0156)
u.mem_write(sym['g_stage3_target_depth'],struct.pack('<3f',*presets))
setv(g_stage3_task_run=1)
for mode,ring,want in [(1,0,64500.019),(1,1,65495.0156),(1,2,65375.0156),
                      (0,1,59595.023785),(2,1,36795.023785)]:
 u.reg_write(UC_ARM_REG_R1,mode)
 raw=call('S3_PlaceDepth',ring)
 assert any(abs(f32(bits)-want)<.004 for bits in (raw,u.reg_read(UC_ARM_REG_S0)))
print('PASS three absolute rough heights and unchanged storage/stack middle heights')


# Exercise the same signed decoder used by drag samples (0x36) and restore (0x33).
with (base/'Objects/Vehicle_Integrated/Vehicle_Integrated.axf').open('rb') as f:
 image=ELFFile(f)
 can_reply=next(int(s['st_value']) for s in image.get_section_by_name('.symtab').iter_symbols()
                if s.name=='s_rx' and s['st_size']==20)+11
out=0x2001fd00
for options,scale in [(0,10),(0x80,100),(0x81,0),(0x82,0)]:
 def config_query():
  assert u.reg_read(UC_ARM_REG_R0)==6 and u.reg_read(UC_ARM_REG_R1)==0x1a
  u.mem_write(can_reply,bytes([0x1a,0,options,0x6b]))
  return 1
 stub('VSP_Query',config_query)
 assert call('RoughXScale')==scale
 if not scale:
  continue
 for command in (0x33,0x36):
  for angle in (-42.5,42.5):
   def pos_query():
    assert u.reg_read(UC_ARM_REG_R0)==6 and u.reg_read(UC_ARM_REG_R1)==command
    raw=int(abs(angle)*scale)
    u.mem_write(can_reply,bytes([command,int(angle<0)])+raw.to_bytes(4,'big')+b'\x6b')
    return 1
   stub('VSP_Query',pos_query)
   u.reg_write(UC_ARM_REG_R1,command)
   u.reg_write(UC_ARM_REG_R2,scale)
   u.reg_write(UC_ARM_REG_R3,out)
   assert call('RoughReadPosition',6)==1
   assert struct.unpack('<f',u.mem_read(out,4))[0]==angle
print('PASS X config and signed drag/restore reads at 0.1 and 0.01 deg/count')


options=0x80
stub('VSP_Query',config_query)
setv(s3_cycle_mode=1,g_low_wheel_hold_ready=1)
capture()
assert val('g_rough_x_scale')==100 and not val('g_rough_precheck_detail')
options=0
frame(0,9)
assert val('g_rough_fault')==10 and val('g_dm_jog_request')==3
print('PASS 0.01 deg/count accepted at precheck and scale change blocks restore')


# Actual ring grip gate: elapsed time alone and wrong physical pose both wait.
setv(s3_cycle_mode=1,s3_module_run=1,s3_pending=3,g_stage3_item=1,
     g_source_parallel_done_mask=0,s3_ring_grip_sent=0,g_it_elapsed_ms=1000)
before=len(clamps)
stub('it_rough_at_target',0)
assert call('it_stage3_ring_grip')==1 and len(clamps)==before
setv(g_source_parallel_done_mask=4)
assert call('it_stage3_ring_grip')==1 and len(clamps)==before
setv(g_it_elapsed_ms=5001)
assert call('it_stage3_ring_grip')==0 and len(clamps)==before
setv(g_it_elapsed_ms=1400)
stub('it_rough_at_target',1)
assert call('it_stage3_ring_grip')==1 and len(clamps)==before+1
assert call('it_stage3_ring_grip')==1 and len(clamps)==before+1
assert 113.0 in [f32(bits) for bits in clamps[-1]]
print('PASS ring clamp waits for Z and physical pose, timeout remains fail-closed, clamps once')


# Replay the shared top sample used after the ring recovery carrier-release dwell.
controller=sym['g_lift_ruler_controller']
u.mem_write(controller+156,struct.pack('<II',1,100))
u.mem_write(controller+272,struct.pack('<q',6984))
setv(s3_locked_top_scale=100)
z_axis=sym['vsp_axis']+88
feedback=82.83
speed=0
def top_position():
 assert u.reg_read(UC_ARM_REG_R0)==5 and u.reg_read(UC_ARM_REG_R1)==z_axis
 cycle=struct.unpack('<I',u.mem_read(z_axis+32,4))[0]
 u.mem_write(z_axis+28,struct.pack('<II',113604,cycle+1))
 u.mem_write(z_axis+64,struct.pack('<f',feedback))
 return 1
def top_speed():
 assert u.reg_read(UC_ARM_REG_R0)==5 and u.reg_read(UC_ARM_REG_R1)==0x35
 u.mem_write(can_reply,bytes([0x35,0,0,speed,0x6b]))
 return 1
stub('RoughTop',None)
stub('RoughFlags',1)
stub('VSP_Position',top_position)
stub('VSP_Query',top_speed)
u.mem_write(z_axis+28,struct.pack('<II',112943,45))
assert call('RoughTop')==1
assert struct.unpack('<II',u.mem_read(z_axis+28,8))==(113604,46)
speed=1
assert call('RoughTop')==0
speed=0
feedback=115.
assert call('RoughTop')==0
print('PASS recovery return refreshes shared Z feedback; moving/off-top samples rejected')
