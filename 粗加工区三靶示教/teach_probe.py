"""One explicit teach action or readback via running SWD, without halt/reset/flash."""
import argparse,hashlib,json,struct,sys,time
from pathlib import Path
BASE=Path(__file__).resolve().parent
sys.path.insert(0,str(BASE.parent/'工创赛'/'tmp'/'turn_probe_deps'))
from elftools.elf.elffile import ELFFile
POINT_NAMES='yaw_deg x_deg z_deg x_mm depth tick x_raw z_raw dm_raw dm_tick x_tick z_tick x_scale z_scale'.split()
ALIGN_NAMES=('valid ticket run pose sequence observed_ms locked_ms calibration firmware cx cy tx ty du dv '
             'target_heading map_heading raw_hwt heading_error map_x map_y hwt_angle_ms hwt_rate_ms').split()
FIELDS=('g_rough_state g_rough_fault g_rough_mask g_rough_point_cursor g_rough_command_sequence '
        'g_rough_command_done_sequence g_rough_disable_authorized g_rough_fault_hold '
        'g_rough_axis_known_mask g_dm_jog_state g_dm_jog_result g_dm_jog_stop_result '
        'g_rough_command_rejected g_stage3_run g_stage3_state g_stage3_phase g_stage3_item '
        'g_low_wheel_hold_ready g_src_now_ms g_rough_request g_rough_enabled g_rough_precheck_detail '
        'g_startup_axes_cause g_lift_ruler_cause g_dm_jog_first_fault g_can_ctrl_fault_latched '
        'g_safety_fault g_rtos_fault g_dm_can2_motor_state g_dm_posvel_holding').split()
ACTIONS={'support':1,'capture':2,'restore':3,'clear':4,'stop':9}
def capture_complete(before,current,ring,seq,issued,raw):
    samples=raw[(ring-1)*192:ring*192]
    ticks=[struct.unpack_from('<I',samples,i*64+44)[0] for i in range(3)]
    return (not current['g_rough_request'] and current['g_stage3_run']==before['g_stage3_run'] and
        current['g_rough_command_done_sequence']==seq and
        current['g_rough_mask']==(before['g_rough_mask']|(1<<(ring-1))) and
        current['g_rough_point_cursor']==before['g_rough_point_cursor']+1 and
        all(((t-issued)&0xffffffff)<0x80000000 for t in ticks) and ticks[0]<ticks[1]<ticks[2])
def image():
    with (BASE/'Objects'/'Vehicle_Integrated'/'Vehicle_Integrated.axf').open('rb') as f:
        elf=ELFFile(f)
        sym={s.name:(int(s['st_value']),int(s['st_size'])) for s in elf.get_section_by_name('.symtab').iter_symbols() if s['st_size']}
        seg=[s for s in elf.iter_segments() if s['p_type']=='PT_LOAD' and 0x08000000<=s['p_paddr']<0x08100000 and s['p_filesz']]
        if len(seg)!=1 or seg[0]['p_paddr']!=0x08000000:raise RuntimeError('unexpected image layout')
        data=seg[0].data()
    assert sym['g_rough_samples'][1]==576 and sym['g_teach_alignment'][1]==92
    assert all(sym[n][1]==4 for n in FIELDS)
    return data,sym
def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('action',choices=['check','read',*ACTIONS])
    cli.add_argument('--uid',help='Explicit CMSIS-DAP unique ID, required for board access')
    cli.add_argument('--run',type=int,default=1)
    cli.add_argument('--ring',type=int,choices=[1,2,3],default=2)
    cli.add_argument('--supported',action='store_true')
    cli.add_argument('--at-last-point',action='store_true')
    cli.add_argument('--hands-clear',action='store_true')
    cli.add_argument('--output',type=Path)
    args=cli.parse_args()
    data,sym=image();digest=hashlib.sha256(data).hexdigest()
    if args.action=='check':
        print(json.dumps(dict(bytes=len(data),flash_sha256=digest,sample_bytes=576,alignment_bytes=92)))
        return
    if not args.uid or not args.output:cli.error('board access requires --uid and a new --output path')
    if args.action=='support' and not args.supported:cli.error('support requires --supported confirmation')
    if args.action=='restore' and not args.at_last_point:cli.error('restore requires --at-last-point confirmation')
    if args.action=='clear' and not args.hands_clear:cli.error('clear requires --hands-clear confirmation')
    with args.output.open('x',encoding='utf8') as output:
        from pyocd.core.helpers import ConnectHelper
        from pyocd.coresight.ap import AccessPort,APv1Address
        from pyocd.probe.debug_probe import DebugProbe
        opts={'cmsis_dap.libusb_backend':'libusb_package','cmsis_dap.prefer_v1':True,'no_config':True}
        session=ConnectHelper.session_with_chosen_probe(blocking=False,options=opts,unique_id=args.uid,
            target_override='cortex_m',connect_mode='attach',auto_open=False,auto_unlock=False,
            resume_on_disconnect=False,no_config=True,frequency=1000000)
        if not session:raise RuntimeError('requested probe unavailable')
        try:
            session.open(init_board=False)
            dp=session.target.dp;dp.connect(DebugProbe.Protocol.SWD)
            ap=AccessPort.create(dp,APv1Address(0))
            if ap.read32(0xe0042000)&0xfff!=0x413 or ap.read32(0xe000edf0)&(1<<17):
                raise RuntimeError('wrong chip or halted CPU; no command sent')
            for offset in range(0,len(data),4096):
                wanted=data[offset:offset+4096]
                if bytes(ap.read_memory_block8(0x08000000+offset,len(wanted)))!=wanted:
                    raise RuntimeError('board flash differs from this isolated AXF; no command sent')
            def read(n):return ap.read32(sym[n][0])
            def blob(n):return bytes(ap.read_memory_block8(*sym[n]))
            def status():return {n:read(n) for n in FIELDS}
            before=status()
            action_success=args.action=='read'
            if args.action in ACTIONS:
                expected={'support':1,'capture':3,'restore':5,'clear':8}
                if before['g_stage3_run']!=args.run or before['g_rough_request']:
                    raise RuntimeError('run mismatch or pending command')
                if args.action in expected and before['g_rough_state']!=expected[args.action]:
                    raise RuntimeError('unexpected teach state; no command sent')
                if args.action=='capture' and (before['g_rough_mask']&(1<<(args.ring-1)) or
                    args.ring!=(2,1,3)[before['g_rough_point_cursor']] ):
                    raise RuntimeError('capture ring must be the current unsaved middle/left/right point')
                seq=before['g_rough_command_sequence']+1
                if seq>0xffffffff:raise RuntimeError('sequence exhausted')
                # The mailbox is committed by request last and consumed once in the CAN owner.
                fields=dict(rough_cmd_run=args.run,rough_cmd_seq=seq,rough_cmd_ring=args.ring,
                            rough_cmd_tick=read('g_src_now_ms'),g_rough_command_sequence=seq)
                for n,v in fields.items():ap.write32(sym[n][0],v)
                ap.write32(sym['g_rough_request'][0],ACTIONS[args.action])
                goals={'support':(3,),'capture':(3,5),'restore':(8,),'clear':(10,),'stop':(9,)}
                deadline=time.monotonic()+3.5
                while time.monotonic()<deadline:
                    current=status()
                    if current['g_rough_state']==9 and args.action!='stop':break
                    if args.action=='stop':
                        stopped=(current['g_dm_jog_state']==8 and current['g_dm_jog_result']==2 and
                                 current['g_dm_jog_stop_result']==1 and not current['g_dm_can2_motor_state'] and
                                 not current['g_dm_posvel_holding'])
                        if not current['g_rough_request'] and stopped:action_success=True;break
                        time.sleep(.05);continue
                    acknowledged=current['g_rough_command_done_sequence']==seq
                    if args.action=='capture':
                        progressed=capture_complete(before,current,args.ring,seq,fields['rough_cmd_tick'],blob('g_rough_samples'))
                        fresh=True
                    else:progressed=fresh=True
                    if (not current['g_rough_request'] and acknowledged and progressed and fresh and
                        current['g_stage3_run']==args.run and current['g_rough_state'] in goals[args.action]):
                        action_success=True;break
                    time.sleep(.05)
            first=status();raw=blob('g_rough_samples');alignment=blob('g_teach_alignment');last=status()
            points=[dict(zip(POINT_NAMES,struct.unpack('<5fIqq6I',raw[i:i+64]))) for i in range(0,576,64)]
            result=dict(action=args.action,action_success=action_success,flash_sha256=digest,board_image_matched=True,
                consistent=all(first[k]==last[k] for k in ('g_stage3_run','g_rough_state','g_rough_mask','g_rough_point_cursor')),
                before=before,status=last,alignment=dict(zip(ALIGN_NAMES,struct.unpack('<13I2i6f2I',alignment))),
                points_by_ring={str(ring):points[(ring-1)*3:ring*3] for ring in (1,2,3)},
                raw_samples_hex=raw.hex(),raw_alignment_hex=alignment.hex(),
                axis_enable_known_mask=last['g_rough_axis_known_mask'],
                unknown_axes=[name for bit,name in ((1,'Z'),(2,'X'),(4,'DM'))
                              if not last['g_rough_axis_known_mask']&bit],
                directions=dict(dm='positive logical angle follows current DM display reference',
                                x='positive x_mm follows configured STARTUP_EXTENSION_EXTEND_SIGN',
                                z='positive depth is configured VEHICLE_LIFT_DOWN_SIGN'),
                pixel_to_mm_calibrated=False,physical_acceptance=False)
            json.dump(result,output,ensure_ascii=False,indent=2)
            print(json.dumps(result,ensure_ascii=False,indent=2))
            if not action_success:raise SystemExit('Action did not obtain matching completion readback; result saved, no retry.')
        finally:
            session.close()
if __name__=='__main__':main()
