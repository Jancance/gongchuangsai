from pathlib import Path
from datetime import datetime
import json, hashlib, time, struct
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'工创赛/tmp/turn_probe_deps'))
from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.coresight.ap import AccessPort, APv1Address
from pyocd.probe.debug_probe import DebugProbe
from pyocd.core.session import Session
from pyocd.probe.cmsis_dap_probe import CMSISDAPProbe
base=Path(__file__).resolve().parent/'logs'
base.mkdir(exist_ok=True)
import sys
project=base.parent.parent/'3.stm32f407工程'
files={'axf':Path(sys.argv[1]) if len(sys.argv)>1 and not sys.argv[1].startswith('--') else project/'Objects/Vehicle_Integrated/Vehicle_Integrated.axf'}
if not __debug__: raise RuntimeError('Run with assertions enabled')
fields='g_source_parallel_poll_first g_vsp_watch_fault_sequence s_schedule g_can_guard_ready g_radar_servo_pulse_us g_radar_clear_done_ms g_radar_grid_command_ms g_radar_scan_submit_result g_radar_grid_result competition_scan_attempts link_ready published_status competition_scan_recovery g_hwt_yaw_deg g_odometry_pose_heading_deg g_radar_scan_first_error g_low_return_cache_ms g_low_return_sync_ms g_low_region g_low_grip_command_ms g_low_accepted_sequence g_source_parallel_state g_source_parallel_cause g_source_parallel_started_mask g_source_parallel_done_mask g_dm_jog_first_fault g_vsp_watch_fault xTickCount g_start_key_count g_boot_app_init_done g_safety_ready g_can_test_result g_zone2_phase g_zone2_completed_legs g_zone2_fault g_zone2_first_fault_reason g_zone2_first_fault_ms g_zone2_first_fault_path_error g_zone2_reference_fault_line g_safety_fault g_rtos_fault g_can_ctrl_fault_latched g_chassis_auto_active g_startup_axes_cause g_startup_axes_state g_low_state g_low_phase g_low_fault g_source_cycle_state g_source_cycle_fault g_source_cycle_item g_source_cycle_pose g_source_cycle_rx g_source_parallel_stop_mask g_stage3_state g_stage3_phase g_stage3_fault g_stage3_placed_count g_stage3_recovered_count g_source_body_step_reason g_it_cause g_lift_ruler_cause s_vm_command_active g_source_side_broadcast_failure g_source_side_stage_failed_wheel g_source_side_unsent_stop_mask rm_status g_zone2_mission_trace'.split()
fields += 'state grid_done scan_map_published published_map pending_grid pending_grid_valid g_radar_grid_timeout g_chassis_auto_state g_chassis_auto_cause s_radar_stow_requested'.split()
x_fields='g_group_extension_state g_group_extension_cause g_extension_home_flags g_extension_home_done_notice g_extension_home_reported g_extension_hold_confirmed g_extension_hold_samples g_startup_group_release_ms g_extension_hold_ready_tick g_eh_first_reason g_eh_first_command g_eh_first_exchange g_startup_extension_current_deg g_extension_home_reference_deg g_extension_home_reference_valid'.split()
fields+=x_fields
fields+='g_can_poll_flags g_can_poll_result g_can_poll_count g_can_poll_valid_mask g_can_poll_protect_mask g_chassis_auto_cut_vm g_chassis_auto_result g_chassis_auto_session g_motion_diag_fault_latched g_motion_auto_stop_cut_vm g_chassis_auto_fault_diagnostic g_zone2_health_first'.split()
fields+='s_mission s_qr_window_open s_qr_window_ms s_qr_retried SAOMA_Data SAOMA_DataReady g_saoma_rx_count g_saoma_rx_errors g_saoma_accept_count g_saoma_reject_count g_saoma_last_result g_saoma_frame_start_ms g_saoma_frame_end_ms'.split()
fields+='g_can_guard_bad_nodes g_can_guard_cause g_motion_block_reason g_motion_allowed s_can_requested s_can_was_ready'.split()
symbols={}
ring=None
with files['axf'].open('rb') as f:
 elf=ELFFile(f)
 seg=[s for s in elf.iter_segments() if s['p_type']=='PT_LOAD' and 0x08000000<=s['p_paddr']<0x08100000 and s['p_filesz']]
 assert len(seg)==1 and seg[0]['p_paddr']==0x08000000 and 0 < seg[0]['p_filesz'] <= 0x100000
 image=seg[0].data()
 for s in elf.get_section_by_name('.symtab').iter_symbols():
  if s.name=='g_x_home_samples':
   assert s['st_size']==640
   ring=int(s['st_value'])
  if s.name=='g_x_home_count': fields.append(s.name)
  if s.name in ('g_rough_z_pick_estimate_ms','g_rough_z_pick_arrival_ms','g_rough_z_place_estimate_ms','g_rough_z_place_arrival_ms') and s['st_size']==4:
   fields.append(s.name)
  if s.name not in fields or not s['st_size']: continue
  item=(int(s['st_value']),(28 if s.name=='s_schedule' else int(s['st_size'])))
  assert s.name not in symbols or symbols[s.name]==item,s.name
  symbols[s.name]=item
assert set(fields)==set(symbols),set(fields)-set(symbols)
for name,size in {'state':12,'g_radar_scan_first_error':6,'published_map':52,'g_radar_grid_result':32,'pending_grid':32,'g_radar_grid_timeout':12,'published_status':20}.items():
 if symbols[name][1]!=size: raise RuntimeError('Unexpected layout: '+name)
def decode_radar(r):
 def raw(name):
  return bytes.fromhex(r[name])
 def grid(name):
  data=raw(name)
  seq,count=struct.unpack_from('<IB',data)
  ids=list(data[5:5+count])
  if count>25 or any(i>24 for i in ids): return None
  return dict(sequence=seq,ids=ids)
 status=r['published_status']
 client=raw('state')
 kind,operation,code,detail=struct.unpack('<BBBxH',raw('g_radar_scan_first_error'))
 timeout=raw('g_radar_grid_timeout')
 active=grid('g_radar_grid_result') if r['grid_done'] else None
 published=raw('published_map')
 sequence=struct.unpack_from('<I',published,16)[0]
 mask=struct.unpack_from('<I',published,24)[0]
 valid=bool(active and r['scan_map_published'] and published[28] and status[3]&255 and
            sequence==active['sequence'] and mask==sum(1<<i for i in set(active['ids'])))
 return dict(stage=status[1],error=status[2],link=r['link_ready'],attempt=r['competition_scan_attempts'],
             recovery=r['competition_scan_recovery'],frames=client[10],overflow=client[11],
             grid=active,pending=grid('pending_grid') if r['pending_grid_valid'] else None,
             map_valid=valid,first_error=[kind,operation,code,detail],
             timeout=dict(ack=timeout[4],status_seen=timeout[5],frames=timeout[6],
                          grid_seen=timeout[7],locked=timeout[8]) if timeout[2] else None,
             schedule=r['s_schedule'][0]&255,phase=r['g_zone2_phase'],fault=r['g_zone2_fault'],path_error=r['g_zone2_first_fault_path_error'],
             can_ready=r['g_can_guard_ready'],wheel_state=r['g_chassis_auto_state'],
             wheel_cause=r['g_chassis_auto_cause'],stow=r['s_radar_stow_requested'])
def decode_x(data):
 tick,seq,cmd,result,phase,flags,payload=struct.unpack('<IIBBBB6s2x',data)
 event=dict(seq=seq,tick=tick,cmd=hex(cmd),result=result,phase=phase,state=(flags>>2)&7,
            notice=bool(flags&1),busy_seen=bool(flags&2),raw=payload.hex())
 if result!=1:return event
 if cmd in (0x36,0x35) and payload[0]<=1:
  sign=-1 if payload[0] else 1
  if cmd==0x36:event['deg']=sign*int.from_bytes(payload[1:5],'big')/(100 if flags&128 else 10)
  else:event['rpm']=sign*int.from_bytes(payload[1:3],'big')/10
 elif cmd==0x27:event['mA']=int.from_bytes(payload[:2],'big')
 elif cmd==0x3b:event['home_flags']=payload[0]
 return event
if ring is not None:
 assert 'g_x_home_count' in symbols and (0x20000000<=ring<=0x20020000-640 or 0x10000000<=ring<=0x10010000-640)
blocks=[]
for addr,size in sorted(symbols.values()):
 lo,hi=addr&~3,(addr+size+3)&~3
 assert 0x10000000<=lo<hi<=0x10010000 or 0x20000000<=lo<hi<=0x20020000
 if blocks and 0<=lo-blocks[-1][1]<=28 and hi-blocks[-1][0]<512:blocks[-1]=(blocks[-1][0],hi)
 else:blocks.append((lo,hi))
if '--check-only' in sys.argv:
 print('X_RING',ring)
 print(f'OFFLINE_OK {len(image)} bytes, {len(symbols)} symbols', flush=True)
 sys.exit(0)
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
 x_cursor=0
 def scan():
  global x_cursor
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
    elif n in ('g_hwt_yaw_deg','g_odometry_pose_heading_deg','g_startup_extension_current_deg','g_extension_home_reference_deg'):row[n]=struct.unpack('<f',val)[0]
    elif n in ('g_can_poll_flags','g_can_poll_result','g_can_poll_count'):row[n]=list(struct.unpack('<4I',val))
    elif n=='g_zone2_health_first':row[n]=list(struct.unpack('<32I',val))
    elif n=='g_chassis_auto_fault_diagnostic':row[n]=list(struct.unpack('<14I',val))
    elif n in ('s_mission','SAOMA_Data'):row[n]=val.split(b'\0')[0].decode('ascii','replace')
    elif n in ('state','published_map','pending_grid','g_radar_grid_timeout','g_radar_grid_result','g_radar_scan_first_error'):row[n]=val.hex()
    elif n in ('s_schedule','published_status','g_radar_servo_pulse_us'):row[n]=list(struct.unpack('<'+'I'*(k//4),val))
    else:row[n]=int.from_bytes(val,'little')
  row['pc13']=(ap.read32(0x40020810)>>13)&1
  row['vm_pe2']=(ap.read32(0x40021014)>>2)&1
  row['halted']=bool(ap.read32(0xe000edf0)&(1<<17))
  row['radar']=decode_radar(row)
  count=row.get('g_x_home_count',0)
  if ring is not None and count!=x_cursor:
   if count<x_cursor:x_cursor=0
   events=[]
   row['x_lost']=max(0,count-x_cursor-32)
   for seq in range(max(x_cursor+1,count-31),count+1):
    item=decode_x(bytes(ap.read_memory_block8(ring+20*((seq-1)%32),20)))
    if item['seq']==seq:events.append(item)
    else:row['x_lost']+=1
   row['x_events']=events
   x_cursor=count
  return row
 with path.open('x',encoding='utf-8',buffering=1) as f:
  def save(r): f.write(json.dumps(r,separators=(',',':'))+'\n')
  save(dict(type='header',axf=str(files['axf']),target_writes=False,flash_sha256=observed.hexdigest(),flash_bytes=len(image),device_id=hex(device)))
  first,last,last_tick,last_state,press,finished=None,None,None,None,None,None
  previous_radar=None
  previous_x=None
  stable=0
  ready=False
  start=time.monotonic()
  while time.monotonic()-start<900:
   wall=time.monotonic()
   r=scan(); save(dict(r,type='sample',time=datetime.now().astimezone().isoformat(),elapsed_s=wall-start))
   x_state=(r['g_group_extension_state'],r['g_group_extension_cause'],r['g_extension_home_reported'])
   if x_state!=previous_x:
    emit('X_HOME',{k:r[k] for k in x_fields})
    previous_x=x_state
   if r.get('x_events'):emit('X_FEEDBACK',r['x_events'])
   if previous_radar!=r['radar']:
    emit('RADAR',r['radar'])
    previous_radar=r['radar']
   if '--snapshot' in sys.argv: break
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
  save(dict(type='end',result=finished or dict(reason='snapshot' if '--snapshot' in sys.argv else 'timeout',started=press is not None),target_writes=False))
 emit('WATCH_END',finished or dict(reason='snapshot' if '--snapshot' in sys.argv else 'timeout',started=press is not None))
finally:
 session.close()
