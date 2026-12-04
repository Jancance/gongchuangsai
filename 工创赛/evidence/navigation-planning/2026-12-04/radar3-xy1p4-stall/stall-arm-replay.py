
from pathlib import Path

# Share the board-free scatter-loader from the route verification.
loader = Path(__file__).resolve().with_name("arm_loader.py")
exec(compile(loader.read_text(encoding="ascii"), str(loader), "exec"), globals())

from unicorn import UC_HOOK_CODE

candidate = len(sys.argv)<3 or sys.argv[2]!="baseline"
nav = symbols["s_nav"][0]
assert symbols["s_nav"][2] == (0x170 if candidate else 0x16c)
clock = 1000
can_flags = can_stamp = 0
can_result = 1
hooks = []

START, RUN, STOP, SETTLE, DONE, VERIFY_ON = 5,6,7,8,9,4
WHEEL_MS, STATUS_MS, STATUS_MISS_STREAK = 19,31,52
STATUS_CURSOR = 70

def symbol(name):
    return symbols[name][0]

def put(name, value):
    write(symbol(name), "I", value)

def get(name):
    return read(symbol(name), "I")[0]

def words(at, values):
    write(at, "I"*len(values), *values)

def hook(name, callback):
    at=symbol(name)&~1
    machine.mem_write(at,b"\x70\x47")
    def dispatch(uc,address,size,unused):
        result=callback(*(uc.reg_read(reg) for reg in (
            arm.UC_ARM_REG_R0,arm.UC_ARM_REG_R1,arm.UC_ARM_REG_R2)))
        if result is not None:
            uc.reg_write(arm.UC_ARM_REG_R0,result)
    hooks.append(machine.hook_add(UC_HOOK_CODE,dispatch,begin=at,end=at))

def read_status(address,slot,reply):
    stamp = machine.reg_read(arm.UC_ARM_REG_R3)
    write(reply+12,"B",can_flags)
    write(stamp,"I",can_stamp)
    return can_result

def power(at, *unused):
    words(at,[1,1,0,3])

hook("xTaskGetTickCount", lambda *_:clock)
hook("CAN1_ReadStatusBounded",read_status)
hook("Power_ReadCommandStatus",power)
hook("vPortEnterCritical",lambda *_:None)
hook("vPortExitCritical",lambda *_:None)

def fixture(state=RUN, session=7):
    global clock
    clock = 1000
    machine.mem_write(nav, bytes(symbols["s_nav"][2]))
    words(nav,[21,session,3])
    words(nav+4*13,[15,15])
    words(nav+WHEEL_MS*4,[clock]*4)
    words(nav+STATUS_MS*4,[clock]*4)
    words(symbol("s_status"),[1]*4)
    words(symbol("s_status_tick"),[clock]*4)
    words(symbol("s_speed_tick"),[clock]*4)
    for name in ("s_fault_diagnostic_valid","g_chassis_auto_cut_vm","s_run_started","s_stop_due",
                 "g_chassis_auto_cause","g_chassis_auto_result","s_can_protect"):
        put(name,0)
    for name,value in (("g_chassis_auto_state",state),("g_chassis_auto_session",7),
                       ("g_chassis_auto_active",int(state!=DONE)),("s_vm_requested",1),
                       ("s_status_valid",15),("s_speed_valid",15),
                       ("g_safety_ready",1),("g_can_guard_ready",1)):
        put(name,value)

def poll(wheel,flags,t,*,stamp=None,result=1):
    global clock,can_flags,can_stamp,can_result
    clock=t
    can_flags=flags
    can_stamp=t if stamp is None else stamp
    can_result=result
    write(nav+STATUS_CURSOR*4,"I",wheel)
    words(nav+WHEEL_MS*4,[clock]*4)
    words(symbol("s_speed_tick"),[clock]*4)
    call("Auto_NavMonitor",clock,7,7,3)

def cut():
    return get("g_chassis_auto_cut_vm")!=0

def fault_address():
    return read(symbol("g_chassis_auto_fault_diagnostic")+12,"I")[0]

def safety_protect():
    call("ChassisAuto_Zone2SafetyReport")
    return get("s_can_protect")

fixture()
poll(0,5,1020)
if not candidate:
    check("baseline first raw 0x05 on wheel 1 trips cause 2",
          cut() and get("g_chassis_auto_cause")==2)
else:
    check("single fresh 0x05 remains in raw wheel and diagnostic flags",
          read(symbol("s_status"),"I")== (5,) and read(symbol("g_can_poll_flags"),"I")== (5,))
    check("monitor keeps the first raw 0x05 in RUN without VM cut",not cut())
    check("ordinary health gate continues after single 0x04",
          call("Auto_NavFeedbackReady",clock)==1)
    call("Auto_CheckLocked",clock)
    check("periodic active check continues after single 0x04",not cut())
    check("safety omits unconfirmed single-wheel 0x04",safety_protect()==0)
    poll(0,1,1340)
    check("a genuine clean next reply clears first hit",not cut())
    poll(0,5,1660)
    check("hit after an intervening clean reply is again first hit",not cut())

    fixture()
    poll(2,5,1020)
    poll(2,5,1340)
    check("two new hits on the same wheel send immediate cause 2",
          cut() and get("g_chassis_auto_cause")==2 and fault_address()==3)
    check("fault diagnostic path still rejects a confirmed hit",
          call("Auto_NavFeedbackReady",clock)==0 and safety_protect()==4)

    fixture()
    poll(0,5,1020)
    poll(1,5,1100)
    check("different wheels never confirm each other",not cut())

    fixture()
    poll(0,5,1020)
    poll(0,5,1020)
    check("duplicate receipt neither refreshes its stamp nor confirms",
          not cut() and read(nav+STATUS_MS*4,"I")==(1020,) and
          read(nav+STATUS_MISS_STREAK*4,"I")==(1,))
    poll(0,5,1660)
    check("first hit plus one missed poll still confirms within 650 ms",cut())

    fixture()
    poll(0,5,1020)
    poll(0,5,1340,result=5)
    check("a missed poll preserves raw evidence and the prior valid timestamp",
          not cut() and read(nav+STATUS_MS*4,"I")==(1020,))
    poll(0,5,1671)
    check("positive observation beyond 650 ms cannot confirm the old hit",not cut())
    poll(0,5,1991)
    check("the new hit can be independently confirmed",cut())

    fixture()
    poll(0,5,1020)
    poll(0,5,1340,result=5)
    poll(0,5,1660,result=5)
    check("two missed replies still invalidate fresh feedback",
          call("Auto_NavFeedbackReady",clock)==0)

    fixture()
    poll(0,5,1020)
    clock=1351
    words(nav+WHEEL_MS*4,[clock]*4)
    check("the ordinary status freshness limit remains 330 ms",
          call("Auto_NavFeedbackReady",clock)==0)

    for flags,label in [(0,"loss of enable"),(4,"stall with loss of enable"),
                        (9,"0x08"),(13,"0x08 together with 0x04")]:
        fixture()
        poll(1,flags,1020)
        check(f"{label} cuts immediately and retains wheel 2",
              cut() and get("g_chassis_auto_cause")==2 and fault_address()==2)

    for state in [START,STOP,SETTLE,DONE]:
        fixture(state)
        poll(0,5,1020)
        call("Auto_CheckLocked",clock)
        check(f"state {state} permits one hit without bypassing independent STOP rules",
              not cut() and safety_protect()==0 and call("Auto_NavFeedbackReady",clock)==1)
    fixture(STOP)
    poll(0,5,1020)
    poll(0,5,1340)
    check("persistent hit still cuts during STOP",cut())
    fixture(VERIFY_ON)
    poll(0,5,1020)
    check("VERIFY_ON retains strict first-hit protection",cut())
    fixture(RUN,session=8)
    poll(0,5,1020)
    check("nonmatching/navigation-inactive session retains first-hit protection",cut())


    fixture(DONE)
    poll(0,5,1020)
    put("g_chassis_auto_state",0)
    put("s_sequence_continue",1)
    put("s_used",0)
    check("warm Begin accepts healthy completed-session data and enters strict VERIFY_ON",
          call("ChassisAuto_Zone2Begin",21,7)==1 and get("g_chassis_auto_state")==VERIFY_ON)
    check("inherited raw 0x05 remains visible but cannot latch safety before fresh arming",
          read(symbol("s_status"),"I")==(5,) and get("s_status_valid")==0 and safety_protect()==0)
    clock=1100
    can_stamp=clock
    call("Auto_NavMonitor",clock,7,8,3)
    check("fresh strict VERIFY_ON reply still trips on 0x04",cut())

    fixture()
    poll(0,5,1020)
    put("s_status_valid",14)
    poll(0,5,1100)
    check("unvalidated prior-session cache never confirms the new session first hit",not cut())

report = {
    "image":str(image.resolve()), "image_sha256":hashlib.sha256(binary).hexdigest(),
    "checks":len(checks), "passed":checks, "hardware_accessed":False,
    "scope":"scatter-loaded Keil Integrated AXF, direct routines on Cortex-M4 with synthetic CAN/RTOS/power fixtures",
    "stubs":["CAN1_ReadStatusBounded","Power_ReadCommandStatus","xTaskGetTickCount",
             "vPortEnterCritical","vPortExitCritical"],
}
name="stall-arm-replay.json" if candidate else "baseline-arm-replay.json"
(root/name).write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
print(f"PASS {len(checks)} assertions for {name}")

