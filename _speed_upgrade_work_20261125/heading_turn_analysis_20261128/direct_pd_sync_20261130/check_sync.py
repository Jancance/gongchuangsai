import json
import re
import struct
import subprocess
import tempfile
from pathlib import Path

import unicorn
from unicorn import arm_const

root = Path('_speed_upgrade_work_20261125')
candidate = root/'turn_tune_prepare_20261128/build_turn_direct_pd_sync_20261130/3.stm32f407工程/CHASSIS'
evidence = root/'heading_turn_analysis_20261128/direct_pd_sync_20261130'
backend = (candidate/'USER/chassis_auto_test.c').read_bytes().decode('gbk')
can = (candidate/'SYSTEM/CAN/can.c').read_bytes().decode('gbk')
legacy = Path('工创赛/evidence/p1-foundation/2026-10-31/four_wheel_sync')

def function(source, name):
    start = re.search(r'(?m)^(?:static )?uint32_t '+name+r'\(', source).start()
    body = source.index('{', start)
    level = 1
    index = body
    while level:
        index += 1
        level += (source[index]=='{') - (source[index]=='}')
    return source[start:index+1]

gate = function(backend, 'Auto_TurnUsesSync')
stopping = function(backend, 'Auto_TurnStopping')
claim = function(backend, 'ChassisAuto_ClaimTurnSync')
tx_start = can.index('else if (sync)')
tx_end = can.index('else mailbox = CAN_Transmit', tx_start)
tx = can[tx_start:tx_end]
assert tx.index('taskENTER_CRITICAL();') < tx.index('ChassisAuto_ClaimTurnSync(') < tx.index('CAN_Transmit(')
assert '(sync ? 0x100U : tx.ExtId)' in can
assert 'ZdtEmm_DecodeAck(0xFFU,reply->Data,reply->DLC)' in can
assert 'CAN1_StopMotor((uint8_t)(index + 1U), &reply)' in backend
assert 's_batch_current.ack_mask == 15U && !Auto_TurnUsesSync()' in backend
assert backend.index('SyncBatch_Finish(&s_turn_sync_batch') < backend.index('Auto_BatchEndLocked(1U,now);')
assert (candidate/'USER/sync_batch.h').read_bytes()==Path(
    '工创赛/tmp/fine_rpm_sync_candidate_20261031/USER/sync_batch.h').read_bytes()

stubs = r"""
typedef uint32_t TickType_t;
typedef struct { uint32_t active; } PowerCommandStatus;
#define portTICK_PERIOD_MS 1
#define pdMS_TO_TICKS(x) (x)
#define CHASSIS_AUTO_START 5U
#define HR_RUN 2U
#define DEBUG_PLAN_TURN_CW90_90 21U
#define CHASSIS_HEADING_MAILBOX_MAX_AGE_MS 100U
static SyncBatch s_turn_sync_batch;
static uint32_t s_mode,s_turn_brake_trial,g_debug_plan_id;
static uint32_t s_stop_due,s_finish_requested,g_heading_exec_request;
static struct { uint32_t request; } g_combined_test;
static uint32_t g_chassis_auto_active,g_chassis_auto_session,g_chassis_auto_state;
static uint32_t g_chassis_auto_cut_vm,g_can_ctrl_fault_latched,s_motor_index,s_vm_requested;
static uint32_t g_vm_test_request,g_startup_axes_vm_request;
static uint32_t g_heading_exec_phase,g_heading_exec_trip,g_heading_exec_backend_session;
static uint32_t s_heading_command_tick, now_ms, healthy, power_on, source_ok;
static uint32_t xTaskGetTickCount(void) { return now_ms; }
static void Power_ReadCommandStatus(PowerCommandStatus *v) { v->active=power_on; }
static uint32_t Auto_BaseHealthy(void) { return healthy; }
static uint32_t App_HeadingRuntimeSource(uint32_t now) { (void)now; return source_ok; }
"""
tests = r"""
static void setup(void) {
    g_chassis_auto_session=g_heading_exec_backend_session=7U;
    g_chassis_auto_state=CHASSIS_AUTO_START; g_heading_exec_phase=HR_RUN;
    g_chassis_auto_active=s_turn_brake_trial=s_vm_requested=g_vm_test_request=1U;
    g_debug_plan_id=21U; now_ms=1078U; s_heading_command_tick=now_ms;
    healthy=power_on=source_ok=1U;
    s_mode=s_stop_due=s_finish_requested=g_combined_test.request=g_heading_exec_request=0U;
    g_chassis_auto_cut_vm=g_can_ctrl_fault_latched=g_startup_axes_vm_request=g_heading_exec_trip=0U;
    ready(&s_turn_sync_batch,1000U); s_motor_index=4U;
}
#define REJECT_WHEN(change) do { setup(); change; CHECK(!ChassisAuto_ClaimTurnSync(7U,s_turn_sync_batch.generation)); } while(0)
uint32_t test_entry(void) {
    uint32_t prior=legacy_entry();
    if (prior&0x80000000U) return prior;
    setup(); CHECK(ChassisAuto_ClaimTurnSync(7U,s_turn_sync_batch.generation));
    CHECK(!ChassisAuto_ClaimTurnSync(7U,s_turn_sync_batch.generation));
    REJECT_WHEN(s_mode=1U);
    REJECT_WHEN(g_debug_plan_id=20U);
    REJECT_WHEN(s_turn_brake_trial=0U);
    REJECT_WHEN(g_chassis_auto_session=8U);
    REJECT_WHEN(g_chassis_auto_state=7U);
    REJECT_WHEN(g_chassis_auto_active=0U);
    REJECT_WHEN(s_motor_index=3U);
    REJECT_WHEN(s_turn_sync_batch.mask=7U);
    REJECT_WHEN(s_stop_due=1U);
    REJECT_WHEN(s_finish_requested=1U);
    REJECT_WHEN(g_combined_test.request=2U);
    REJECT_WHEN(g_heading_exec_request=2U);
    REJECT_WHEN(g_chassis_auto_cut_vm=1U);
    REJECT_WHEN(g_can_ctrl_fault_latched=1U);
    REJECT_WHEN(healthy=0U);
    REJECT_WHEN(s_vm_requested=0U);
    REJECT_WHEN(g_vm_test_request=0U);
    REJECT_WHEN(power_on=0U);
    REJECT_WHEN(g_startup_axes_vm_request=1U);
    REJECT_WHEN(g_heading_exec_phase=3U);
    REJECT_WHEN(g_heading_exec_trip=1U);
    REJECT_WHEN(g_heading_exec_backend_session=8U);
    REJECT_WHEN(source_ok=0U);
    REJECT_WHEN(s_heading_command_tick=978U);
    REJECT_WHEN(now_ms=1100U);
    return failure?(0x80000000U|failure):checks;
}
"""
base = (legacy/'sync_gate_checks.c').read_text(encoding='utf-8')
base = base.replace('#include "src/sync_batch.h"', '#include "sync_batch.h"')
base = base.replace('uint32_t test_entry(void)', 'static uint32_t legacy_entry(void)')
with tempfile.TemporaryDirectory(prefix='cw-sync-check-') as temp:
    path = Path(temp)
    (path/'sync_batch.h').write_bytes((candidate/'USER/sync_batch.h').read_bytes())
    (path/'test.c').write_text('\n'.join([base,stubs,gate,stopping,claim,tests]),encoding='utf-8')
    (path/'test.sct').write_text(
        'LR_ROM 0x08000000 0x100000 { ER_ROM 0x08000000 0x100000 { test.o (i.test_entry, +First) *(+RO) } RW_RAM 0x20000000 0x20000 { *(+RW,+ZI) } }\n',
        encoding='ascii')
    arm=Path('D:/Keil_v5/ARM/arm5_compiler/bin')
    subprocess.run([arm/'armcc.exe','--cpu','Cortex-M3','--c99','--split_sections','-O1','-c','test.c','-o','test.o'],cwd=path,check=True)
    subprocess.run([arm/'armlink.exe','--entry','test_entry','--scatter','test.sct','test.o','--library_type=microlib','-o','test.axf'],cwd=path,check=True)
    data=(path/'test.axf').read_bytes()
    header=struct.unpack_from('<16sHHIIIIIHHHHHH',data)
    emulator=unicorn.Uc(unicorn.UC_ARCH_ARM,unicorn.UC_MODE_THUMB|unicorn.UC_MODE_MCLASS)
    emulator.mem_map(0x08000000,0x100000)
    emulator.mem_map(0x20000000,0x20000)
    for i in range(header[10]):
        kind,off,addr,_,size,_,_,_=struct.unpack_from('<8I',data,header[5]+i*header[9])
        if kind==1 and size:
            emulator.mem_write(addr,data[off:off+size])
    stop=0x080ff000
    emulator.reg_write(arm_const.UC_ARM_REG_SP,0x2001fff0)
    emulator.reg_write(arm_const.UC_ARM_REG_LR,stop|1)
    emulator.emu_start(header[4]|1,stop,count=1000000)
    count=emulator.reg_read(arm_const.UC_ARM_REG_R0)
    assert 0<count<0x80000000 and emulator.reg_read(arm_const.UC_ARM_REG_PC)==stop,count
print(json.dumps({'passed':True,'arm_checks':count,'source_checks':7,'hardware_accessed':False}))
