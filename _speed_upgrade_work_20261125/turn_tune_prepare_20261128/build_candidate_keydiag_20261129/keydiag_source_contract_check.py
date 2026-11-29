from pathlib import Path
root=Path(r'_speed_upgrade_work_20261125/turn_tune_prepare_20261128/build_candidate_keydiag_20261129')
src=root/'3.stm32f407工程'/'CHASSIS'/'USER'
serial=(src/'app_serial_runtime.c').read_bytes().decode('cp936')
heading=(src/'app_heading_runtime.c').read_bytes().decode('cp936')
motion=(src/'app_motion_runtime.c').read_bytes().decode('cp936')
header=(src/'app_serial_internal.h').read_bytes().decode('cp936')
ca=serial.index('void App_TurnTuneCancelSnapshot'); cb=serial.index('static void App_TurnTuneFlushEvents',ca)
capture=serial[ca:cb]
fa=serial.index('static void App_TurnTuneFlushEvents'); flush=serial[fa:serial.index('\r\n#endif',fa)]
sa=motion.index('void App_CombinedTestStop'); stop=motion[sa:motion.index('void MotionStop',sa)]
ca=motion.index('void App_CombinedTestStep'); combined=motion[ca:]
ha=heading.index('void App_HeadingRuntimeStep'); heading_step=heading[ha:]
checks={
 'trip_fallback_captures_before_fault_cleanup': 'if (cause == 1U) App_TurnTuneCancelSnapshot(cause,0U,g_heading_exec_request);' in heading and heading.index('App_TurnTuneCancelSnapshot(cause,0U,g_heading_exec_request);') < heading.index('AppMotion_InternalFaultCapture(cause);'),
 'combined_stop_skips_terminal_then_captures_pre_cleanup': stop.index('if (g_combined_test.state >= 3U)') < stop.index('App_TurnTuneCancelSnapshot(cause,g_combined_test.request,g_heading_exec_request);') < stop.index('g_heading_exec_request = 0U;'),
 'combined_request_sampled_before_clear': combined.index('App_TurnTuneCancelSnapshot(1U,request,g_heading_exec_request);') < combined.index('g_combined_test.request = 0U;'),
 'heading_local_request_sampled_before_trip': heading_step.index('App_TurnTuneCancelSnapshot(1U,0U,request);') < heading_step.index('App_HeadingRuntimeTrip(1U);'),
 'cxl1_encoder_has_13_fields_and_crc': 'memcpy(frame,"CXL1,",5U);' in flush and 'for(i=0U;i<13U;i++)' in flush and 'crc=App_SerialCrc(frame,used);' in flush,
 'snapshot_captures_required_fields': all(x in capture for x in ('s_turn_tune_cancel_fields[0]','s_turn_tune_cancel_fields[12]','combined_request','heading_request','key.event_count','key.raw','key.raw_edge_tick','key.press_tick','key.release_tick','g_serial_motion_state','g_cancel_source_tag')),
 'stop_snapshot_only_copies_fields': not any(x in capture for x in ('snprintf(','App_SerialCrc(','App_DebugSendString(','Power_Disable(','App_CombinedTestStop(','ChassisAuto_Abort(')),
 'pending_retries_until_send_success': 's_turn_tune_cancel_pending=1U;' in capture and 'else if(s_turn_tune_cancel_pending)' in flush and 'if(is_cancel)s_turn_tune_cancel_pending=0U;' in flush and flush.index('App_DebugSendString(frame)==1U') < flush.index('if(is_cancel)s_turn_tune_cancel_pending=0U;'),
 'pc13_tagged_and_local_start_resets': 'g_cancel_source_tag=APP_CANCEL_SOURCE_PC13;' in serial and 'g_cancel_source_tag=APP_CANCEL_SOURCE_UNKNOWN;' in serial,
 'serial_stop_tagged_and_serial_start_resets': 'g_cancel_source_tag=APP_CANCEL_SOURCE_SERIAL_STOP;' in serial and serial.count('g_cancel_source_tag=APP_CANCEL_SOURCE_UNKNOWN;')>=2,
 'motion_stop_tagged': 'g_cancel_source_tag=APP_CANCEL_SOURCE_MOTION_STOP;' in motion,
 'isolated_turn_skips_radar_servo_departure': 'if (!APP_BASELINE40_ACTIVE && !APP_TURN_TUNE_ACTIVE && g_combined_test.index==0U && phase==HR_RUN' in motion,
 'unknown_source_zero': 'APP_CANCEL_SOURCE_UNKNOWN 0U' in header,
}
for name,ok in checks.items(): print(('PASS' if ok else 'FAIL'),name)
if not all(checks.values()): raise SystemExit(1)
print(f'PASS {len(checks)}/{len(checks)} source contracts')


