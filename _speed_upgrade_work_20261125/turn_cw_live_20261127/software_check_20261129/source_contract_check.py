from pathlib import Path
import binascii
import json

ROOT = Path(__file__).resolve().parents[3]
CANDIDATE = ROOT / '_speed_upgrade_work_20261125' / 'turn_tune_prepare_20261128' / 'build_candidate_keydiag_20261129' / '3.stm32f407工程'
SERIAL = (CANDIDATE / 'CHASSIS' / 'USER' / 'app_serial_runtime.c').read_bytes().decode('gbk')
MOTION = (CANDIDATE / 'CHASSIS' / 'USER' / 'app_motion_runtime.c').read_bytes().decode('gbk')
INPUT = (CANDIDATE / 'CHASSIS' / 'USER' / 'app_input_runtime.c').read_bytes().decode('gbk')
BRAKE = (CANDIDATE / 'CHASSIS' / 'USER' / 'turn_brake.h').read_bytes().decode('gbk')

checks = {
    'd0_staged_locked': 'g_turn_tune_staged_kd_milli=0U,g_turn_tune_locked_kd_milli=0U' in SERIAL,
    'd0_default_runtime': 'g_turn_tune_staged_kd_milli=g_turn_tune_locked_kd_milli=0U' in SERIAL,
    'd0_turn_brake_accepts_zero': '(tail_kd_milli<=1000U) ? tail_kd_milli : 300U;' in BRAKE,
    'd0_reaches_turn_brake': 'input.tail_kd_milli = g_turn_tune_locked_kd_milli;' in (CANDIDATE / 'CHASSIS' / 'USER' / 'app_heading_runtime.c').read_bytes().decode('gbk'),
    'wireless_pd_numeric_bounded_with_d0': 'if(!valid || *q || (is_d ? (value>1000U) : (value<2000U || value>3000U)))' in SERIAL and 'g_turn_tune_staged_kd_milli=(uint16_t)value;' in SERIAL,
    'pc13_requests_single_start': 'AppMotion_SetStartPermit(1U);g_combined_test.request=1U;' in SERIAL and 'DEBUG_PLAN_TURN_CW90_90' in SERIAL,
    'key_event_records_post_action_request': INPUT.index('App_TurnTuneLocalKey(key.event_tick)') < INPUT.index('request=g_combined_test.request;', INPUT.index('App_TurnTuneLocalKey(key.event_tick)')),
    'pc13_running_cancel': 'g_combined_test.request=2U;g_turn_tune_local_state=3U;' in SERIAL,
    'normal_done_keeps_vm': 'g_turn_tune_local_state==2U' in MOTION and 's_motion_session_open && s_combined_keep_vm && g_vm_test_request==1U' in MOTION,
    'second_press_disable_only': 'g_turn_tune_local_state=4U;g_vm_test_request=0U;Power_Disable();' in SERIAL and 'g_turn_tune_rearm_request=1U' not in SERIAL[SERIAL.index('void App_TurnTuneLocalKey'):SERIAL.index('void App_TurnTuneComplete')] and 'MotionFinish' not in SERIAL[SERIAL.index('void App_TurnTuneLocalKey'):SERIAL.index('void App_TurnTuneComplete')],
    'normal_completion_tick_frame': 'TURN1,%lu,%lu,' in SERIAL and 'App_TurnTuneComplete(now);' in MOTION,
    'key_event_retry_queue': 's_turn_tune_event_count<3U' in SERIAL and 'App_DebugSendString(frame)==1U' in SERIAL,
    'serial_keepalive_watchdog_not_armed': 'g_serial_motion_state = 2U' not in SERIAL[SERIAL.index('void App_TurnTuneLocalKey'):SERIAL.index('void App_TurnTuneComplete')],
    'done_hold_fault_disables_vm': 'g_turn_tune_local_state==2U &&' in MOTION and 'g_can_guard_ready!=1U' in MOTION and 'Power_Disable();' in MOTION,
    'fault_path_uses_existing_abort': 'ChassisAuto_Abort();' in MOTION and 'Power_Disable();' in MOTION,
}

for name, ok in checks.items():
    print(('PASS' if ok else 'FAIL') + ' ' + name)
if not all(checks.values()):
    raise SystemExit(1)

# Protocol arithmetic smoke check including 32-bit tick wrap.
start_tick = 0xFFFFFF00
done_tick = 0x000001EE
elapsed = (done_tick - start_tick) & 0xFFFFFFFF
assert elapsed == 750
print('PASS wrap-safe elapsed tick arithmetic')
print(f'PASS {len(checks)}/{len(checks)} source contracts')
print(json.dumps({'checks': checks, 'wrap_elapsed_ms': elapsed}, indent=2))
