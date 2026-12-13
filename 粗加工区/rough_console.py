"""Single read or explicit single command. No reset, flash, start or automatic retries."""
import sys,struct,json,hashlib,argparse
from datetime import datetime
from pathlib import Path
base=Path(__file__).resolve().parent
sys.path.insert(0,str(base.parent/'工创赛/tmp/turn_probe_deps'))
from elftools.elf.elffile import ELFFile
parser=argparse.ArgumentParser()
parser.add_argument('action',choices=['check','read','support','capture','restore','clear','stop'])
args=parser.parse_args()
with (base/'Objects/Vehicle_Integrated/Vehicle_Integrated.axf').open('rb') as f:
 elf=ELFFile(f)
 seg=[s for s in elf.iter_segments() if s['p_type']=='PT_LOAD' and 0x08000000<=s['p_paddr']<0x08100000 and s['p_filesz']]
 if len(seg)!=1 or seg[0]['p_paddr']!=0x08000000:raise RuntimeError('Unexpected image layout')
 image=seg[0].data()
 sizes={s.name:s['st_size'] for s in elf.get_section_by_name('.symtab').iter_symbols() if s['st_size']}
 symbols={s.name:s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols() if s['st_size']}
fields=('g_boot_app_init_done g_radar_zone_selected g_radar_zone_ready g_safety_ready g_vm_test_request g_can_test_result g_rough_state g_rough_request g_rough_fault g_rough_enabled g_rough_mask g_rough_frames '
 'g_stage3_run g_stage3_state g_stage3_item g_stage3_phase g_stage3_fault g_stage3_rx g_stage3_rx_bad '
 'g_stage3_placed_count g_stage3_recovered_count g_low_wheel_hold_ready g_it_rejected g_it_cause '
 'g_startup_axes_state g_startup_axes_cause g_lift_ruler_cause g_dm_jog_first_fault '
 'g_zone2_phase g_zone2_fault g_safety_fault g_rtos_fault g_can_ctrl_fault_latched '
 'g_source_parallel_state g_source_parallel_cause g_source_parallel_started_mask '
 'g_source_parallel_done_mask g_source_parallel_stop_mask g_source_parallel_start_skew_ms '
 'g_vsp_watch_fault g_vsp_watch_fault_sequence g_vsp_watch_samples g_dm_jog_state '
 'g_dm_jog_result g_dm_jog_stop_result g_stage3_tray_prefetch_item '
 'g_stage3_tray_prefetch_writes g_it_action g_it_request g_it_state g_it_carrier_auto_done '
 'g_startup_group_pwm_result g_startup_group_release_ms g_it_carrier_deg '
 'g_it_carrier_auto_deg').split()
fields.extend(n for n in ('g_rough_z_pick_estimate_ms','g_rough_z_pick_arrival_ms',
 'g_rough_z_place_estimate_ms','g_rough_z_place_arrival_ms') if n in symbols)
fields.extend(n for n in ('g_rough_x_scale','g_rough_precheck_detail') if n in symbols)
for n in fields+['g_source_parallel_poll_first','g_rough_time','g_rough_point','g_rough_residual','g_rough_live']:
 if n not in symbols:raise RuntimeError('Missing '+n)
for n in fields:
 if sizes[n] not in (1,2,4) or symbols[n]%sizes[n]:raise RuntimeError('Invalid scalar '+n)
digest=hashlib.sha256(image).hexdigest()
if args.action=='check':
 print('Offline symbols OK',len(image),digest);sys.exit(0)
from pyocd.core.helpers import ConnectHelper
from pyocd.coresight.ap import AccessPort,APv1Address
from pyocd.probe.debug_probe import DebugProbe
from pyocd.core.session import Session
from pyocd.probe.cmsis_dap_probe import CMSISDAPProbe
opts={'cmsis_dap.libusb_backend':'libusb_package','cmsis_dap.prefer_v1':True,'no_config':True}
transport=Session(None,options=opts)
session=ConnectHelper.session_with_chosen_probe(blocking=False,options=opts,unique_id='2df771c4',
 target_override='cortex_m',connect_mode='attach',auto_open=False,auto_unlock=False,
 resume_on_disconnect=False,no_config=True,frequency=1000000)
if not session:raise RuntimeError('Expected CMSIS-DAP unavailable')
try:
 session.open(init_board=False)
 dp=session.target.dp
 dp.connect(DebugProbe.Protocol.SWD)
 ap=AccessPort.create(dp,APv1Address(0))
 if ap.read32(0xe0042000)&0xfff!=0x413 or ap.read32(0xe000edf0)&(1<<17):raise RuntimeError('Unexpected device or halted')
 for i in range(0,len(image),4096):
  wanted=image[i:i+4096]
  if bytes(ap.read_memory_block8(0x08000000+i,len(wanted)))!=wanted:raise RuntimeError('Image mismatch')
 def read(n):return ap.read_memory(symbols[n],sizes[n]*8)
 def point(n,i=0):
  data=bytes(ap.read_memory_block8(symbols[n]+24*i,24))
  return dict(zip(['yaw_deg','x_deg','z_deg','x_mm','depth','tick'],struct.unpack('<5fI',data)))
 row={n:read(n) for n in fields}
 row.update(sha256=digest,time=datetime.now().isoformat(),action=args.action,
   residual=list(struct.unpack('<3i',bytes(ap.read_memory_block8(symbols['g_rough_residual'],12)))),
   poll_first=dict(zip(
    ['valid','sequence','run_id','item','kind','axis','node','reason','phase','flags','options',
     'position_tick','position_cycle','started_mask','done_mask','dm_state','dm_result',
     'dm_first_fault','dm_stop_result','now_ms','before','current','goal','reply'],
    [*struct.unpack('<20I3f',bytes(ap.read_memory_block8(symbols['g_source_parallel_poll_first'],92))),
     bytes(ap.read_memory_block8(symbols['g_source_parallel_poll_first']+92,8)).hex()])),
   live=point('g_rough_live'),points=[point('g_rough_point',i) for i in range(3)])
 events=['start','tray_turn','lower','clamp','rise','place_xz','teach_begin','teach_end','release','return_xz','end']
 pairs=[(0,1),(1,2),(2,3),(3,4),(4,5),(5,8),(4,6),(6,7),(7,8),(8,9),(9,10)]
 row['timing']=[]
 arrival='g_rough_z_arrival_by_item'
 if sizes.get(arrival)==36:
  raw=struct.unpack('<9I',bytes(ap.read_memory_block8(symbols[arrival],36)))
  names=['tray_pick','ring_place','ring_pick']
  row['z_arrival_ms']=[dict(zip(names,raw[i:i+3])) for i in range(0,9,3)]
 tray_pick='g_rough_tray_pick_ticks'
 if sizes.get(tray_pick)==48:
  raw=struct.unpack('<12I',bytes(ap.read_memory_block8(symbols[tray_pick],48)))
  names=['z_ack','height_window','zero_speed','clamp']
  row['tray_pick_ticks']=[dict(zip(names,raw[i:i+4])) for i in range(0,12,4)]
 for i in range(3):
  t=struct.unpack('<11I',bytes(ap.read_memory_block8(symbols['g_rough_time']+44*i,44)))
  elapsed={events[a]+'-to-'+events[b]:(t[b]-t[a])&0xffffffff for a,b in pairs if t[a] and t[b]}
  if t[0] and t[10]:
   elapsed['net_without_teach']=((t[10]-t[0])&0xffffffff)-elapsed.get('teach_begin-to-teach_end',0)
  row['timing'].append(dict(ticks=dict(zip(events,t)),ms=elapsed))
 if any(read(n)!=row[n] for n in ['g_rough_state','g_stage3_item','g_stage3_run','g_rough_mask']):
  raise RuntimeError('Transition during snapshot, no command')
 print(json.dumps(row))
 (base/'records').mkdir(exist_ok=True)
 with (base/'records'/'samples.jsonl').open('a',encoding='utf8') as out:out.write(json.dumps(row)+'\n')
 if args.action!='read':
  state,cmd={'support':(1,1),'capture':(3,2),'restore':(5,3),'clear':(8,4),'stop':(None,9)}[args.action]
  if state is not None and (read('g_rough_state')!=state or read('g_rough_request') or
     read('g_stage3_phase')!=11 or read('g_stage3_state')!=5 or not read('g_low_wheel_hold_ready')):
   raise RuntimeError('State mismatch, no command')
  if state is None and read('g_rough_state') not in range(1,9):raise RuntimeError('Not in manual stage')
  ap.write32(symbols['g_rough_request'],cmd);dp.flush()
  print('Request submitted; read again to verify completion.')
finally:session.close()
