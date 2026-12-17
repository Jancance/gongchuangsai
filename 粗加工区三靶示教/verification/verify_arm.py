"""Execute this isolated target's linked Cortex-M4 code. Every IO is stubbed."""
from pathlib import Path
import sys,struct,json,binascii,re
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root.parent/'工创赛'/'tmp'/d) for d in ('position_alignment_deps','turn_probe_deps')]
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_CODE,UC_HOOK_MEM_INVALID
from unicorn.arm_const import *
from elftools.elf.elffile import ELFFile
image=root/'Objects'/'Vehicle_Integrated'/'Vehicle_Integrated.axf'
with image.open('rb') as f:
 elf=ELFFile(f)
 symbols={s.name:int(s['st_value']) for s in elf.get_section_by_name('.symtab').iter_symbols()}
 sections=[(s['sh_addr'],s.data()) for s in elf.iter_sections()
           if s['sh_flags']&2 and s['sh_type']!='SHT_NOBITS' and 0x08000000<=s['sh_addr']<0x08100000]
class Board:
 def __init__(self):
  self.u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS);self.mock={};self.clock=1000
  for a,n in ((0x08000000,0x100000),(0x10000000,0x10000),(0x20000000,0x20000)):
   self.u.mem_map(a,n)
  for a,b in sections:self.u.mem_write(a,b)
  self.u.reg_write(UC_ARM_REG_C1_C0_2,0xf00000);self.u.reg_write(UC_ARM_REG_FPEXC,0x40000000)
  self.u.hook_add(UC_HOOK_MEM_INVALID,lambda u,a,p,n,v,d:print('unmapped',hex(p),n))
  self.stub('xTaskGetTickCount',lambda:self.clock)
  self.stub('vPortEnterCritical',0);self.stub('vPortExitCritical',0)
 def put(self,**kw):
  for k,v in kw.items():self.u.mem_write(symbols[k],struct.pack('<f' if isinstance(v,float) else '<I',v))
 def get(self,k):return struct.unpack('<I',self.u.mem_read(symbols[k],4))[0]
 def stub(self,k,f):
  a=symbols[k]&~1;self.mock[a]=f
  def hook(u,pc,size,data):
   v=self.mock[pc];v=v() if callable(v) else v
   u.reg_write(UC_ARM_REG_R0,v or 0);u.reg_write(UC_ARM_REG_PC,u.reg_read(UC_ARM_REG_LR))
  self.u.hook_add(UC_HOOK_CODE,hook,begin=a,end=a)
 def call(self,k,*args):
  self.u.reg_write(UC_ARM_REG_SP,0x2001fff0);self.u.reg_write(UC_ARM_REG_LR,0x080ffff1)
  for i,v in enumerate(args):self.u.reg_write(UC_ARM_REG_R0+i,v)
  try:self.u.emu_start(symbols[k]|1,0x080ffff0,count=500000)
  except Exception:
   pc=self.u.reg_read(UC_ARM_REG_PC)
   nearest=sorted(((abs(v-pc),n,hex(v)) for n,v in symbols.items()))[:5]
   print('ARM exception',k,hex(pc),nearest)
   raise
  assert self.u.reg_read(UC_ARM_REG_PC)==0x080ffff0,(k,hex(self.u.reg_read(UC_ARM_REG_PC)))
  return self.u.reg_read(UC_ARM_REG_R0)
 def packet(self,head,values):
  if head=='O3T' and len(values)==4:values=list(values)+[self.clock]
  payload=(head+','+','.join(map(str,values))+',').encode()
  wire=payload+f'{binascii.crc_hqx(payload,0xffff):04X}'.encode()
  assert len(wire)<192
  self.u.mem_write(symbols['s3_input'],wire+b'\0');self.put(s3_used=len(wire))
  return self.call('Stage3_Line',self.clock)
results=[]
def passed(name):results.append(name);print('PASS',name)
def setup():
 b=Board()
 for n,v in [('TeachBodyHeld',1),('TeachLockResult',1),('Stage3_PositionChainActive',1),
   ('it_platform',1),('StartupAxes_Holding',1),('SourceBodyStep_Busy',0),
   ('VehicleSourceParallel_Owns',0),('Stage3_FastTransferStopPending',0),
   ('RoughTop',1),('SingleTeach_ReferencesReady',1),('RoughXScale',100),('it_dm_fresh',1),
   ('RoughFlags',1),('RoughControl',1),('RoughSync',1),('StartupAxes_SetExtensionHoldTarget',0),
   ('GPIO_ReadInputDataBit',1),('DM_CAN2_CancelRead',0),('RoughZeroSpeed',1)]:
  b.stub(n,v)
 b.put(s3_module_run=1,s3_cycle_mode=1,g_stage3_run=1,g_stage3_locked_run=1,
       g_stage3_state=5,g_stage3_phase=11,g_low_wheel_hold_ready=1,g_can_guard_ready=1,
       g_vm_test_request=1,g_it_state=2,g_rough_state=1,g_dm_posvel_holding=1,
       g_stage3_item=0,g_it_request=0,g_stage3_request=0,g_startup_axes_cause=0,
       g_lift_ruler_cause=0,g_dm_jog_first_fault=0,g_source_body_step_request=0,g_dm_can2_velocity_rad_s=0.0)
 b.sample=[180.,20.,200.,2.,20000.]
 def sample():
  address=b.u.reg_read(UC_ARM_REG_R0)
  # ARM AAPCS 8-byte int64 alignment: 24-byte prefix, two int64, seven uint32.
  data=struct.pack('<5fIqq7I',*b.sample,b.clock,2000,20000,1234,b.clock,b.clock,b.clock,100,100,0)
  b.u.mem_write(address,data[:64])
  return 1
 b.stub('RoughSample',sample)
 return b
def command(b,seq,cmd,ring=0):
 b.packet('O3T',[1,seq,cmd,ring]);b.call('RoughService',b.clock)
def fresh(b):
 b.clock+=60;b.put(g_dm_can2_read_cycle=b.get('g_dm_can2_read_cycle')+1,g_dm_can2_state=4)
 b.call('RoughService',b.clock)
def disable(b):
 command(b,1,1)
 assert b.get('g_rough_state')==2,(b.get('g_rough_state'),b.get('g_rough_fault'),b.get('g_rough_precheck_detail'))
 b.put(g_dm_jog_state=8,g_dm_jog_result=2,g_dm_jog_stop_result=1,g_dm_posvel_holding=0,g_dm_can2_motor_state=0)
 fresh(b);assert b.get('g_rough_state')==3
def capture(b,seq,ring):
 command(b,seq,2,ring)
 for _ in range(3):fresh(b)
b=setup();disable(b)
for seq,ring,mask in ((2,2,2),(3,1,3),(4,3,7)):
 capture(b,seq,ring);assert b.get('g_rough_mask')==mask,(b.get('g_rough_state'),b.get('g_rough_fault'),b.get('g_rough_mask'))
assert b.get('g_rough_state')==5 and b.get('g_rough_point_cursor')==3
saved=bytes(b.u.mem_read(symbols['g_rough_samples'],192*3))
fresh(b);assert bytes(b.u.mem_read(symbols['g_rough_samples'],192*3))==saved
command(b,5,3)
for _ in range(3):fresh(b)
assert b.get('g_rough_state')==7 and b.get('g_dm_jog_request')==7
b.put(g_dm_posvel_holding=1,g_dm_jog_state=7,g_dm_can2_motor_state=1)
fresh(b);assert b.get('g_rough_state')==8
command(b,6,4);assert b.get('g_rough_state')==10
fresh(b);assert b.get('g_rough_state')==10
passed('linked RoughService: middle/left/right mask 2/3/7; 9 fresh samples; saved hold; explicit restore; final hold')
b=setup();disable(b);capture(b,2,2)
b.packet('O3T',[1,2,2,1]);assert b.get('g_rough_request')==0 and b.get('g_rough_command_rejected')==1
b.packet('O3T',[2,3,2,1]);assert b.get('g_rough_request')==0
passed('wire command replay and cross-run command rejected')
b=setup();b.packet('O3T',[1,1,1,0]);b.clock+=1001;b.call('RoughService',b.clock)
assert b.get('g_rough_state')==1 and b.get('g_rough_command_rejected')==1
passed('expired authorization cannot disable')
for scenario in ('half_disable','feedback_timeout','feedback_failed','unstable','drift','interrupt','restore_failed'):
 b=setup();disable(b)
 if scenario=='half_disable':
  b.put(g_rough_state=2);b.stub('RoughControl',0);fresh(b)
 elif scenario=='feedback_timeout':
  b.clock+=301;b.call('RoughService',b.clock)
 elif scenario=='feedback_failed':
  b.stub('RoughSample',0);fresh(b)
 elif scenario=='unstable':
  command(b,2,2,2);fresh(b);b.sample[0]+=2.;fresh(b)
 elif scenario=='drift':
  b.stub('TeachBodyHeld',0);fresh(b)
 elif scenario=='interrupt':
  command(b,2,9)
 else:
  for seq,ring in ((2,2),(3,1),(4,3)):capture(b,seq,ring)
  b.stub('RoughSync',0);command(b,5,3)
  for _ in range(3):fresh(b)
 assert b.get('g_rough_state')==9,(scenario,b.get('g_rough_state'))
 fault=b.get('g_rough_fault');assert fault
 b.packet('O3T',[1,100,1,0]);fresh(b)
 assert b.get('g_rough_state')==9 and b.get('g_rough_fault')==fault
 passed('first fault remains latched: '+scenario)
# Actual OX2 parser and actual ring102; platform station identity is a stub.
b=Board()
station=struct.pack('<II4B3B3Bx16s',1,1,10,1,3,2,2,1,5,2,1,3,b'')
def station_read():
 b.u.mem_write(b.u.reg_read(UC_ARM_REG_R0),station);return 1
b.stub('AppZone2_StationRead',station_read)
b.stub('station_observation_fresh',1);b.stub('pixel_due',0);b.stub('RingStation',1)
b.put(s3_module_run=1,g_stage3_run=1,g_stage3_pose=1,g_stage3_state=2,pixel_started=1,s_live_map_heading_deg=20.)
b.u.mem_write(symbols['s_mission']+32,struct.pack('<I',1))
def ox(seq,stage,ex=0,ey=0,yaw=0,age=20,valid=1):
 return [1,1,seq,valid,960000+ex,540000+ey,960000,540000,1,2,2,age,stage,yaw]
b.packet('OX2',ox(1,2));assert b.get('s3_valid')==0
b.put(g_stage3_pose=1)
b.packet('OX2',ox(2,1,15000,15000,1000))
assert b.get('s3_valid')==2
b.packet('OX2',ox(3,2,10000,-10000))
assert b.get('s3_valid')==1
b.packet('OX2',ox(3,2,0,0));assert b.get('s3_seq')==3
b.packet('OX2',ox(4,2,10001,0));assert b.get('s3_valid')==2
b.packet('OX2',ox(5,2,0,0,age=501));assert b.get('s3_valid')==0
passed('actual OX2 decoder/ring102: no R1 reject, R1 15px/1deg, R2 +/-10px, beyond window, replay, age 501ms')
payload=b'OX2,1,1,6,1,960000,540000,960000,540000,1,2,2,0,2,0,'
b.u.mem_write(symbols['s3_input'],payload+b'0000\0');b.put(s3_used=len(payload)+4)
before=b.get('g_stage3_rx_bad');b.call('Stage3_Line',b.clock)
assert b.get('g_stage3_rx_bad')==before+1
passed('actual parser rejects bad CRC')
b=Board();b.put(pixel_started=1,pixel_clock_ms=100,g_stage3_state=2,s3_module_run=1)
b.u.mem_write(symbols['g_pixel_trace'],struct.pack('<I',1));b.clock=5100
assert b.call('TeachPixelExpired',1)==1
assert struct.unpack('<I',b.u.mem_read(symbols['g_pixel_trace']+4,4))[0]==2
passed('timeout result 2 never becomes successful lock result 1')
sys.path.insert(0,str(root))
from teach_console import decode
b=setup();disable(b)
for seq,ring in ((2,2),(3,1),(4,3)):capture(b,seq,ring)
wire=[]
def snprintf():
 # The Keil locale/heap startup is not run. Stub only libc formatting and IO;
 # execute the firmware exporter argument preparation, record selection and CRC.
 u=b.u;out=u.reg_read(UC_ARM_REG_R0);capacity=u.reg_read(UC_ARM_REG_R1)
 address=u.reg_read(UC_ARM_REG_R2);fmt=bytearray()
 while True:
  v=u.mem_read(address+len(fmt),1)[0]
  if not v:break
  fmt.append(v)
 slot=3
 def word(index):
  return u.reg_read(UC_ARM_REG_R0+index) if index<4 else struct.unpack('<I',u.mem_read(u.reg_read(UC_ARM_REG_SP)+4*(index-4),4))[0]
 def value(match):
  nonlocal slot
  code=match.group(0)
  if code.endswith('f'):
   if slot&1:slot+=1
   raw=struct.pack('<II',word(slot),word(slot+1));slot+=2
   return code%struct.unpack('<d',raw)[0]
  number=word(slot);slot+=1
  if code.endswith('d') and number&0x80000000:number-=0x100000000
  return code.replace('l','')%number
 result=re.sub(r'%(?:0\d+|\.\d+)?l?[duXf]',value,fmt.decode()).encode()
 u.mem_write(out,result[:capacity-1]+b'\0');return len(result)
b.stub('__2snprintf',snprintf)
def send():
 address=b.u.reg_read(UC_ARM_REG_R0);size=b.u.reg_read(UC_ARM_REG_R1)
 line=bytes(b.u.mem_read(address,size));assert size<=256 and decode(line)
 wire.append(line);return 1
b.stub('USART6_VisionSend',send)
b.packet('O3T',[1,5,8,0])
for _ in range(13):
 b.clock+=31;b.call('RoughTelemetry',b.clock)
assert [decode(x)[0] for x in wire]==['R3S','R3A','R3H']+['R3P']*9+['R3E']
assert [int(decode(x)[1]) for x in wire if decode(x)[0]=='R3P']==[1]*9
assert len([decode(x) for x in wire if decode(x)[0]=='R3P' and int(decode(x)[2])==2])==3
passed('linked exporter with libc/UART stubs: 13 CRC-valid bounded records, 9 raw samples, host decoder roundtrip')
b=setup();b.clock=2001;b.packet('O3T',[1,1,1,0,1000])
assert b.get('g_rough_request')==0 and b.get('g_rough_command_rejected')==1
passed('delayed transport authorization rejected using MCU timestamp')
b=Board()
b.stub('S3_Config',1);b.stub('S3_Teach',0);b.stub('S3_ReadActual',0)
b.stub('jiazhua',lambda:(_ for _ in ()).throw(AssertionError('automatic gripper command')))
b.put(g_region_dispatch_area=3,g_stage3_state=5,g_stage3_phase=11,s3_module_run=1)
b.call('Stage3_Service',1000)
assert b.get('g_stage3_phase')==11 and b.get('g_it_request')==0
passed('actual Stage3_Service phase 11 never releases, advances item or leaves station')
b=setup();b.stub('S3_Config',1);b.stub('S3_Teach',0);b.stub('S3_ReadActual',0)
b.stub('TeachPixelExpired',0);b.stub('V9_HwtReady',1);b.stub('AppZone2_StationVisualAligned',1)
b.put(g_stage3_state=2,g_stage3_phase=6,s3_valid=1,s3_seq=3,s3_rx_tick=1000,s3_age=0,g_chassis_auto_active=0)
b.u.mem_write(symbols['v9_observation']+24,struct.pack('<II',1,1))
b.u.mem_write(symbols['g_teach_alignment'],struct.pack('<II',1,1))
b.u.mem_write(symbols['g_pixel_trace'],struct.pack('<I',1))
b.call('Stage3_Service',1000)
assert b.get('g_stage3_state')==4 and b.get('g_stage3_align_done')==1
assert struct.unpack('<I',b.u.mem_read(symbols['g_pixel_trace']+4,4))[0]==1
passed('actual successful Stage3 alignment records result 1 before pose advances and config locks')
b=Board()
b.put(g_stage3_test_first_item=0,g_stage3_test_count=1,g_stage3_task_run=1,g_stage3_task_batch=1,
      g_stage3_cycle_mode=1,g_stage3_pick_depth=11203.47,g_stage3_carrier_yaw=29.5)
for n,fmt,values in (
 ('g_stage3_colors','3I',(2,1,5)),('g_stage3_slot_colors','3I',(2,1,5)),('g_stage3_positions','3I',(2,1,3)),
 ('g_stage3_target_yaw','3f',(221.,180.,142.)),('g_stage3_target_x','3f',(6.,0.,5.)),
 ('g_stage3_target_depth','3f',(64500.,60795.,65375.)),('g_stage3_recovery_depth','3f',(65495.,)*3)):
 b.u.mem_write(symbols[n],struct.pack('<'+fmt,*values))
assert b.call('S3_Config')==1
b.u.mem_write(symbols['g_stage3_slot_colors'],struct.pack('<3I',2,2,5))
assert b.call('S3_Config')==0
passed('actual S3_Config admits first-slot single item and rejects invalid three-slot color mapping')
# The zero row angle in a fine packet is unrelated to the measured HWT error.
b=Board();b.stub('RingStation',1);b.stub('station_observation_fresh',1);b.stub('pixel_due',0)
b.put(pixel_started=1,s_live_map_heading_deg=20.)
b.u.mem_write(symbols['s_mission']+32,struct.pack('<I',1))
b.u.mem_write(symbols['ring_ref'],struct.pack('<3If',1,1,1,19.))
b.u.mem_write(symbols['v9_observation'],struct.pack('<8I8i2I4I',1,1,3,2,980,1,1,1,0,0,0,0,0,0,960,540,2,0,960000,540000,960000,540000))
def heading_read():
 b.u.mem_write(b.u.reg_read(UC_ARM_REG_R0),struct.pack('<6I2f',1,1000,1000,1000,1,3,20.,0.));return 1
b.stub('App_HeadingSourceRead',heading_read)
assert b.call('V9_HwtReady')==1
b.put(s_live_map_heading_deg=20.01)
assert b.call('V9_HwtReady')==0
passed('fine row-angle zero cannot replace HWT: 1deg accepted, 1.01deg rejected')
for scenario in ('pre_support_drift','pre_support_bad_command','pre_support_failed_precheck'):
 b=setup()
 if scenario=='pre_support_drift':b.stub('TeachBodyHeld',0);b.call('RoughService',b.clock)
 elif scenario=='pre_support_bad_command':
  b.packet('O3T',[1,1,2,2]);b.call('RoughService',b.clock)
 else:
  b.stub('RoughTop',0);command(b,1,1)
 assert b.get('g_dm_jog_request')!=3 and b.get('g_rough_disable_authorized')==0,scenario
 if scenario!='pre_support_bad_command':assert b.get('g_rough_fault_hold')==1
 passed('no disable or gripper release before supported authorization: '+scenario)
b=setup();b.stub('TeachBodyHeld',0);b.call('RoughService',b.clock)
b.put(g_vehicle_key=1);b.call('RoughService',b.clock)
assert b.get('g_rough_fault_hold')==0 and b.get('g_dm_jog_request')==3
passed('true STOP overrides pre-support fault hold')
# Continuous module/controller path. Physical readiness and actuator completion
# remain explicit plant stubs; RM_Start, S3_Config, Stage3_Service, tray grip,
# PX_LOCK and TeachLockResult execute their linked production instructions.
b=Board();grips=[]
for name,v in [('SingleTeach_ReferencesReady',1),('it_at_top',1),('Low_Busy',0),
 ('SourceBodyStep_Busy',0),('S3_ReadActual',0),('S3_Teach',0),('V9_HwtReady',1),
 ('Stage3_FastTransferStopPending',0),('S3_MapConfirm',1),('S3_SafeTopPulses',0),
 ('S3_RotateNeedsRehome',0),('AppZone2_StationApproaching',0),('Buzzer_StartTimed',0)]:
 b.stub(name,v)
def grip():
 grips.append(struct.unpack('<f',struct.pack('<I',b.u.reg_read(UC_ARM_REG_S0)))[0]);return 1
b.stub('jiazhua',grip)
b.put(g_safety_ready=1,g_can_test_result=1,g_it_state=2,g_stage3_pick_depth=11203.47,
 g_stage3_carrier_yaw=29.5,g_stage3_observe_yaw=180.55,pixel_started=1,pixel_clock_ms=900)
b.u.mem_write(symbols['rm_task'],struct.pack('<12I',1,1,2,2,1,5,2,1,3,2,1,5))
for name,values in [('g_stage3_target_yaw',(221.,180.,142.)),('g_stage3_target_x',(6.,0.,5.)),
 ('g_stage3_target_depth',(64500.,60795.,65375.)),('g_stage3_recovery_depth',(65495.,)*3)]:
 b.u.mem_write(symbols[name],struct.pack('<3f',*values))
b.u.mem_write(symbols['g_lift_ruler_controller']+160,struct.pack('<I',100))
b.u.mem_write(symbols['g_pixel_trace'],struct.pack('<I',1))
b.call('RM_Start',b.clock)
assert b.get('g_stage3_test_count')==1 and grips==[133.],(b.get('g_stage3_test_count'),grips)
b.put(g_it_request=0,g_it_state=2)
b.call('Stage3_Service',b.clock)
assert b.get('g_stage3_state')==2 and b.get('g_stage3_config_ready')==1
pose=b.get('g_stage3_pose')
def aligned():
 b.u.mem_write(symbols['g_teach_alignment'],struct.pack('<II',1,1));return 1
b.stub('AppZone2_StationVisualAligned',aligned)
b.put(s3_seq=3,s3_valid=1,s3_age=20,s3_rx_tick=b.clock,g_low_wheel_hold_ready=1)
b.u.mem_write(symbols['v9_observation']+24,struct.pack('<II',1,1))
b.call('Stage3_Service',b.clock)
assert b.get('g_stage3_state')==4 and b.call('TeachLockResult',1)==1
b.call('Stage3_Service',b.clock)
assert b.get('g_stage3_state')==5 and b.get('s3_count')==1
def complete():
 action=b.get('g_it_request')
 b.put(g_it_action=action,g_it_request=0,g_it_state=2)
 b.call('Stage3_Service',b.clock)
for _ in range(12):
 if b.get('g_stage3_phase')==5 and b.get('s3_pending')==3:
  break
 if b.get('g_it_request'):complete()
 else:b.call('Stage3_Service',b.clock)
assert b.get('g_stage3_phase')==5
# Execute the real tray helper; mock only its physical completed-axis boundary.
b.u.mem_write(symbols['it_command']+16,struct.pack('<I',4))
b.put(g_source_parallel_started_mask=4,g_source_parallel_done_mask=4)
assert b.call('it_stage3_tray_grip')==1
assert b.get('s3_tray_grip_sent')==1 and grips[-1]==58.
b.clock+=100
complete()
if b.get('g_stage3_phase')==6:b.call('Stage3_Service',b.clock)
assert b.get('g_stage3_phase')==7 and b.get('g_it_request')==4
complete()
assert b.get('g_stage3_phase')==11 and b.get('g_rough_state')==1 and b.get('g_stage3_item')==0
b.call('Stage3_Service',b.clock)
assert b.get('g_it_request')==0 and b.get('g_stage3_item')==0 and grips[-1]==58.
passed('continuous real RM_Start -> S3_Config -> Stage3 alignment/result1 -> config lock -> first item -> support wait; plant actuator completion injected')
def scheduled():
 b=setup();disable(b)
 for name in ('Low_Service','SC_SideFaultStopService','Vision_Poll','LiftRuler_DebugService'):
  b.stub(name,0)
 b.put(g_startup_axes_state=4,g_startup_axes_vm_request=1,g_group_extension_state=4,
       g_group_extension_vm_request=1,sg_dm_started=1,g_startup_group_go=1,
       g_lift_ruler_rejected=0,g_dm_jog_request=0)
 b.exchange_result=1;b.driver_flags=0;b.queries=0
 def power():
  b.u.mem_write(b.u.reg_read(UC_ARM_REG_R0),struct.pack('<4I',1,1,0,1));return 0
 def exchange():
  cmd=bytes(b.u.mem_read(b.u.reg_read(UC_ARM_REG_R0),2))
  assert cmd==b'\x3a\x6b',cmd
  b.queries+=1
  address=b.u.reg_read(UC_ARM_REG_R3)
  b.u.mem_write(address,b'\0'*20)
  b.u.mem_write(address+10,bytes([3,0x3a,b.driver_flags,0x6b]))
  return b.exchange_result
 def dm_service():
  b.put(g_dm_can2_read_cycle=b.get('g_dm_can2_read_cycle')+1,
        g_dm_can2_state=4,g_dm_can2_feedback_tick=b.clock)
  return 0
 b.stub('Power_ReadCommandStatus',power);b.stub('StartupAxis_Exchange',exchange)
 b.stub('DM_CAN2_ModuleService',dm_service)
 b.stub('DM_CAN2_SourceTransitionPending',0)
 return b
for cursor in range(3):
 b=scheduled();b.put(g_rough_point_cursor=cursor)
 for _ in range(60):
  b.clock+=20;b.call('Integration10_Service');b.call('StartupAxes_Safety',1)
  assert b.get('g_rough_state')==3 and b.get('g_startup_axes_state')==4 and b.get('g_startup_axes_cause')==0
 assert b.queries>=20,b.queries
 passed('real Integration10 -> StartupAxes/GroupExtension -> 20ms Safety, disabled target wait 1200ms: ring '+str((2,1,3)[cursor]))
b=scheduled()
b.clock+=20;b.call('Integration10_Service');b.clock+=160;b.call('StartupAxes_Safety',1)
assert b.get('g_startup_axes_state')==5 and b.get('g_startup_axes_cause')==2
passed('real 150ms startup service watchdog still detects missing scheduler')
for case in ('offline','protect','unexpected_enable'):
 b=scheduled()
 if case=='offline':b.exchange_result=0
 elif case=='protect':b.driver_flags=8
 else:b.driver_flags=1
 b.clock+=20;b.call('Integration10_Service')
 assert b.get('g_group_extension_state')==5 and b.get('g_startup_axes_state')==5
 passed('real disabled X 3A supervision detects '+case)
b=setup();b.stub('TeachBodyHeld',0);b.packet('O3T',[1,1,9,0]);b.call('RoughService',b.clock)
assert b.get('g_dm_jog_request')==3 and b.get('g_rough_fault_hold')==0
b.put(g_dm_jog_request=0,g_vehicle_key=1)
for _ in range(5):b.call('RoughService',b.clock)
assert b.get('g_dm_jog_request')==0
passed('same-cycle drift plus STOP wins; held STOP does not restart DM stop transaction')
b=setup();disable(b)
for seq,ring in ((2,2),(3,1),(4,3)):capture(b,seq,ring)
command(b,5,3)
for _ in range(3):fresh(b)
b.put(g_dm_posvel_holding=1,g_dm_jog_state=7,g_dm_can2_motor_state=1)
fresh(b);assert b.get('g_rough_state')==8 and not b.get('g_rough_disable_authorized')
b.stub('TeachBodyHeld',0);b.put(g_dm_jog_request=0);fresh(b)
assert b.get('g_rough_fault_hold')==1 and b.get('g_dm_jog_request')==0
passed('successful restore revokes old disable authorization; later ordinary drift preserves powered hold')
for enabled in (0,1):
 b=scheduled();b.driver_flags=enabled
 b.put(g_rough_state=9,g_rough_fault=5,g_rough_fault_hold=0,g_rough_disable_authorized=1,
       g_rough_stop_issued=1,g_dm_jog_request=0,g_stage3_state=9,g_stage3_fault=12)
 for _ in range(60):
  b.clock+=20;b.call('Integration10_Service');b.call('StartupAxes_Safety',1)
  assert b.get('g_startup_axes_state')==4 and b.get('g_rough_fault')==5
  assert b.get('g_dm_jog_request')==0
 assert b.queries>=20
 passed('state9 partial-disable 1200ms real safety scheduling preserves first fault and observes X enable='+str(enabled))
from teach_probe import capture_complete
before=dict(g_stage3_run=1,g_rough_mask=0,g_rough_point_cursor=0)
current=dict(g_rough_request=0,g_stage3_run=1,g_rough_command_done_sequence=2,g_rough_mask=2,g_rough_point_cursor=1)
raw=bytearray(576)
for i,t in enumerate((1000,1020,1040)):struct.pack_into('<I',raw,192+i*64+44,t)
assert capture_complete(before,current,2,2,1000,raw)
for key,value in (('g_rough_command_done_sequence',1),('g_rough_mask',0),('g_rough_point_cursor',0),('g_stage3_run',2),('g_rough_request',2)):
 bad=current|{key:value};assert not capture_complete(before,bad,2,2,1000,raw)
assert not capture_complete(before,current,2,2,1001,raw)
passed('host capture waits own completion sequence, mask/cursor advance and all three fresh samples; old state3 cannot succeed')
b=setup();disable(b);b.put(g_dm_can2_read_cycle=b.get('g_dm_can2_read_cycle')+1,g_dm_can2_state=4)
command(b,2,2,2)
assert b.get('g_rough_state')==4 and b.get('rough_count')==0
for i in range(3):
 fresh(b)
 if i<2:assert b.get('g_rough_mask')==0
assert b.get('g_rough_mask')==2
samples=bytes(b.u.mem_read(symbols['g_rough_samples']+192,192))
times=[struct.unpack_from('<I',samples,i*64+44)[0] for i in range(3)]
assert times[2]-times[0]>=120
passed('capture discards in-flight completion and requires three post-confirm reads spanning at least 120ms')
b=setup();disable(b);command(b,2,2,2);b.stub('RoughZeroSpeed',0);fresh(b)
assert b.get('g_rough_state')==9 and b.get('g_rough_mask')==0
passed('nonzero or unavailable X/Z speed rejects capture')
b=Board()
b.stub('RoughStop',0);b.stub('VehicleArm_Exchange',0)
b.put(g_rough_enabled=3,g_rough_axis_known_mask=3)
assert b.call('RoughControl',5,0)==0
assert b.get('g_rough_enabled')==3 and b.get('g_rough_axis_known_mask')==2
passed('failed Z disable has unknown bit, cached enable value never certifies Z disabled')
report={'kind':'linked ARM Cortex-M4 execution with clock, CAN, pose IO stubs',
        'hardware_used':False,'cases':results,'image':str(image)}
(root/'verification'/'arm-results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print('PASS',len(results),'groups')
