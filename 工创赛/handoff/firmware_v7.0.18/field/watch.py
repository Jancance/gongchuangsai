from pathlib import Path
from datetime import datetime
import json, hashlib, time, struct
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.coresight.ap import AccessPort, APv1Address
from pyocd.probe.debug_probe import DebugProbe
from pyocd.core.session import Session
from pyocd.probe.cmsis_dap_probe import CMSISDAPProbe
base=Path(__file__).resolve().parent
fw=base.parent
key='Vehicle_Integrated'
files={ext:fw/(key+'-v7.0.16.'+ext) for ext in ['bin','axf']}
for ext,p in files.items():assert hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name in (fw/'SHA256.txt').read_text(encoding='utf8').splitlines()
image=files['bin'].read_bytes()
fields='g_source_parallel_poll_first g_vsp_watch_fault_sequence s_schedule g_can_guard_ready g_radar_servo_pulse_us g_radar_clear_done_ms g_radar_grid_command_ms g_radar_scan_submit_result g_radar_grid_result competition_scan_attempts link_ready published_status competition_scan_recovery g_hwt_yaw_deg g_odometry_pose_heading_deg g_radar_scan_first_error g_low_return_cache_ms g_low_return_sync_ms g_low_region g_low_grip_command_ms g_low_accepted_sequence g_source_parallel_state g_source_parallel_cause g_source_parallel_started_mask g_source_parallel_done_mask g_dm_jog_first_fault g_vsp_watch_fault xTickCount g_start_key_count g_boot_app_init_done g_safety_ready g_can_test_result g_zone2_phase g_zone2_completed_legs g_zone2_fault g_zone2_first_fault_reason g_zone2_first_fault_ms g_zone2_first_fault_path_error g_zone2_reference_fault_line g_safety_fault g_rtos_fault g_can_ctrl_fault_latched g_chassis_auto_active g_startup_axes_cause g_startup_axes_state g_low_state g_low_phase g_low_fault g_source_cycle_state g_source_cycle_fault g_source_cycle_item g_source_cycle_pose g_source_cycle_rx g_source_parallel_stop_mask g_stage3_state g_stage3_phase g_stage3_fault g_stage3_placed_count g_stage3_recovered_count g_source_body_step_reason g_it_cause g_lift_ruler_cause s_vm_command_active g_source_side_broadcast_failure g_source_side_stage_failed_wheel g_source_side_unsent_stop_mask rm_status g_zone2_mission_trace'.split()
symbols={}
with files['axf'].open('rb') as f:
 elf=ELFFile(f)
 seg=[s for s in elf.iter_segments() if s['p_type']=='PT_LOAD' and 0x08000000<=s['p_paddr']<0x08100000 and s['p_filesz']]
 assert len(seg)==1 and seg[0]['p_paddr']==0x08000000 and seg[0].data()==image
 for s in elf.get_section_by_name('.symtab').iter_symbols():
  if s.name not in fields or not s['st_size']: continue
  item=(int(s['st_value']),(28 if s.name=='s_schedule' else int(s['st_size'])))
  assert s.name not in symbols or symbols[s.name]==item,s.name
  symbols[s.name]=item
assert set(fields)==set(symbols),set(fields)-set(symbols)
blocks=[]
for addr,size in sorted(symbols.values()):
 lo,hi=addr&~3,(addr+size+3)&~3
 assert 0x10000000<=lo<hi<=0x10010000 or 0x20000000<=lo<hi<=0x20020000
 if blocks and 0<=lo-blocks[-1][1]<=28 and hi-blocks[-1][0]<512:blocks[-1]=(blocks[-1][0],hi)
 else:blocks.append((lo,hi))
opts={'cmsis_dap.libusb_backend':'libusb_package','cmsis_dap.prefer_v1':True,'no_config':True}
transport_options=Session(None,options=opts)
session=ConnectHelper.session_with_chosen_probe(blocking=False,options=opts,unique_id='2df771c4',target_override='cortex_m',connect_mode='attach',auto_open=False,auto_unlock=False,resume_on_disconnect=False,no_config=True,frequency=1000000)
if session is None: raise RuntimeError('CMSIS-DAP 2df771c4 unavailable')
def emit(tag,value):print(tag+' '+json.dumps(value,ensure_ascii=True),flush=True)
try:
 session.open(init_board=False)
 dp=session.target.dp
 dp.connect(DebugProbe.Protocol.SWD)
 ap=AccessPort.create(dp,APv1Address(0))
 device=ap.read32(0xe0042000)
 if device&0xfff!=0x413 or ap.read32(0xe000edf0)&(1<<17):raise RuntimeError('Unexpected device or halted core')
 observed=hashlib.sha256(); mismatch=None
 for i in range(0,len(image),4096):
  wanted=image[i:i+4096]
  got=bytes(ap.read_memory_block8(0x08000000+i,len(wanted)))
  observed.update(got)
  if mismatch is None and got!=wanted:mismatch=i+next(j for j,pair in enumerate(zip(got,wanted)) if pair[0]!=pair[1])
 if mismatch is not None:raise RuntimeError(f'Flash mismatch at 0x{0x08000000+mismatch:08x}; read SHA256={observed.hexdigest()}')
 emit('FLASH_OK',dict(bytes=len(image),sha256=observed.hexdigest()))
 path=base/f'run-{datetime.now():%Y%m%d-%H%M%S-%f}.jsonl'
 emit('WATCH_LOG',str(path))
 def scan():
  row={}
  for lo,hi in blocks:
   raw=bytes(ap.read_memory_block8(lo,hi-lo))
   for n,(a,k) in symbols.items():
    if not lo<=a or a+k>hi:continue
    val=raw[a-lo:a-lo+k]
    if n=='g_zone2_mission_trace':
     words=struct.unpack_from('<34I',val)
     row['trace']=dict(zip(('key_ms','scan_start_ms','scan_end_ms','return_ms','page1_ms','failure_ms'),words[:6]))
     row['trace']['navigation']=[list(words[i:i+2]) for i in range(6,22,2)]
     row['trace']['station']=[list(words[i:i+2]) for i in range(22,34,2)]
    elif n=='g_source_parallel_poll_first':
     row[n]=dict(zip('valid sequence run_id item kind axis node reason phase flags options position_tick position_cycle started_mask done_mask dm_state dm_result dm_first_fault dm_stop_result now_ms before current goal reply'.split(),struct.unpack('<20I3f8s',val)))
     row[n]['reply']=row[n]['reply'].hex()
    elif n in ('g_hwt_yaw_deg','g_odometry_pose_heading_deg'):row[n]=struct.unpack('<f',val)[0]
    elif n in ('g_radar_grid_result','g_radar_scan_first_error'):row[n]=val.hex()
    elif n in ('s_schedule','published_status','g_radar_servo_pulse_us'):row[n]=list(struct.unpack('<'+'I'*(k//4),val))
    else:row[n]=int.from_bytes(val,'little')
  row['pc13']=(ap.read32(0x40020810)>>13)&1
  row['vm_pe2']=(ap.read32(0x40021014)>>2)&1
  row['halted']=bool(ap.read32(0xe000edf0)&(1<<17))
  return row
 with path.open('x',encoding='utf-8',buffering=1) as f:
  def save(r): f.write(json.dumps(r,separators=(',',':'))+'\n')
  save(dict(type='header',target_writes=False,flash_sha256=observed.hexdigest(),flash_bytes=len(image),device_id=hex(device)))
  first,last,last_tick,last_state,press,finished=None,None,None,None,None,None
  stable=0
  ready=False
  start=time.monotonic()
  while time.monotonic()-start<900:
   wall=time.monotonic()
   r=scan(); save(dict(r,type='sample',time=datetime.now().astimezone().isoformat(),elapsed_s=wall-start))
   tick=r['xTickCount']; advance=(tick-last_tick)&0xffffffff if last_tick is not None else 1
   last_tick=tick
   standby=0<advance<0x80000000 and all(r[k]==1 for k in ('pc13','g_boot_app_init_done','g_safety_ready','g_can_test_result')) and not any(r[k] for k in ('g_start_key_count','g_zone2_phase','g_zone2_fault','g_safety_fault','g_rtos_fault','g_can_ctrl_fault_latched','g_chassis_auto_active','g_startup_axes_cause','g_it_cause','vm_pe2','s_vm_command_active','halted'))
   if not standby or (last is not None and wall-last>.50): first=None;stable=0
   if standby:
    if first is None:first=wall
    stable+=1
    if stable>=12 and wall-first>=2 and not ready:
     emit('WATCH_READY',dict(samples=stable,tick=tick));ready=True
   else:
    if ready and not r['g_start_key_count'] and press is None:emit('READY_LOST',dict(tick=tick))
    ready=False
   last=wall
   if r['g_start_key_count'] and press is None:
    press=r['trace']['key_ms'] or tick
    emit('WATCH_START',dict(tick=press))
   state=tuple(r[k] for k in ('g_start_key_count','g_zone2_phase','g_zone2_completed_legs','g_zone2_fault','g_low_fault','g_stage3_fault','g_boot_app_init_done','g_can_test_result','g_safety_ready','vm_pe2','pc13'))
   state+=tuple(r['published_status'][:3])+tuple(r['g_radar_servo_pulse_us'])
   if state!=last_state:
    emit('WATCH_STATE',dict(key=state[0],phase=state[1],legs=state[2],fault=state[3],low_fault=state[4],stage3_fault=state[5],boot=state[6],can=state[7],safety=state[8],vm=state[9],pc13=state[10],tick=tick,radar=state[11:],nav=r['s_schedule'][0]));last_state=state
   reason=None
   if press is not None:
    if advance>0x80000000:reason='reset'
    elif r['halted']:reason='halted'
    elif r['g_zone2_fault'] or r['g_zone2_phase']==7:reason='fault'
    elif r['g_safety_fault'] or r['g_rtos_fault'] or r['g_can_ctrl_fault_latched']:reason='first_fault'
    elif r['g_zone2_phase']==13:reason='completed' if r['g_zone2_completed_legs']==8 else 'terminal_incomplete'
   if reason and finished is None:
    press=r['trace']['key_ms'] or press
    finish_tick=(r['trace']['return_ms'] if reason=='completed' else r['g_zone2_first_fault_ms'] or r['trace']['failure_ms']) or tick
    finished=dict(reason=reason,time_ms=(finish_tick-press)&0xffffffff if reason!='reset' else None,trace=r['trace'],phase=r['g_zone2_phase'],legs=r['g_zone2_completed_legs'],fault=r['g_zone2_fault'],first_fault=r['g_zone2_first_fault_reason'],low_fault=r['g_low_fault'],source_fault=r['g_source_cycle_fault'],stage3_fault=r['g_stage3_fault'],fault_line=r['g_zone2_reference_fault_line'])
    stop_at=wall if reason=='reset' else wall+3
    save(dict(finished,type='terminal'));emit('WATCH_TERMINAL',finished)
   if finished is not None and wall>=stop_at:break
   time.sleep(max(0,.20-(time.monotonic()-wall)))
  save(dict(type='end',result=finished or dict(reason='timeout',started=press is not None),target_writes=False))
 emit('WATCH_END',finished or dict(reason='timeout',started=press is not None))
finally:
 session.close()
