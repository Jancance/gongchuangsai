"""Check the production Zone 2 step and batch output in the linked Cortex-M4 image."""

import math
from pathlib import Path

loader = Path(__file__).resolve().with_name("arm_loader.py")
exec(compile(loader.read_text(encoding="ascii"), str(loader), "exec"), globals())

from unicorn import UC_HOOK_CODE

TRACK, SECTION_ZERO, STOP, FAILED = 8, 9, 5, 7
LINE, TURN, S_LINE = 0, 2, 3
ACTIVE = 6
NOW, END, ZERO_ACK, DUE = 2000, 1800, 1865, 2010
GENERATION, SESSION, EPOCH = 17, 7, 3
POSITION_MASK, WHEEL_MS, LAST_REPLY_MS, TX_MASK, WHEEL_RPM = 13, 19, 42, 43, 56
SCHEDULE_ROUTE_VISITED = 0x538
SCHEDULE_LEG, SCHEDULE_START_ID = 16, 28
SCHEDULE_ROUTE_POINTS = SCHEDULE_ROUTE_VISITED-892
SCHEDULE_QR_EDGE = SCHEDULE_ROUTE_VISITED+9
STATIONARY_TURN = 3
SPAN_BASE, SPAN_SIZE = 808, 68
original = "--baseline" in sys.argv[2:]
trajectory = symbols["s_trajectory"][0]
schedule = symbols["s_schedule"][0]
matches = re.findall(r"^\s*\d+\s+s_session\s+(0x[\da-fA-F]+)\s+", listing, re.M)
session_variable = min(int(value, 16) for value in matches)
directions = bytes(machine.mem_read(symbols["g_chassis_forward_direction"][0], 4))

batches = []
stop_requests = []
can = {}
map_pose = {}
hwt = {}

def put(name, value):
    address, _, size = symbols[name]
    write(address, {1: "B", 4: "I"}[size], value)

def get(name):
    address, _, size = symbols[name]
    return read(address, {1: "B", 4: "I"}[size])[0]

def hook(name, callback):
    address = symbols[name][0] & ~1
    machine.mem_write(address, b"\x70\x47")

    def dispatch(uc, _, __, ___):
        regs = [arm.UC_ARM_REG_R0, arm.UC_ARM_REG_R1, arm.UC_ARM_REG_R2, arm.UC_ARM_REG_R3]
        result = callback(*(uc.reg_read(reg) for reg in regs))
        if result is not None:
            uc.reg_write(regs[0], result)

    machine.hook_add(UC_HOOK_CODE, dispatch, begin=address, end=address)

def read_can(at, *_):
    machine.mem_write(at, bytes(240))
    write(at, "19I", 1, can["session"], EPOCH, 6, 0, 0, can.get("batch_ready", 1), can["generation"],
          can["generation"], 15, can["ack"], 0, 0, can["mask"], 15,
          can["zero_ack"], can["confirmed"], can["ready"], DUE)
    write(at + WHEEL_MS*4, "4I", *can["wheel_ms"])
    write(at + LAST_REPLY_MS*4, "I", can["last_reply"])
    write(at + TX_MASK*4, "I", can["tx"])
    write(at + WHEEL_RPM*4, "4i", *can["rpm"])

def read_map(at, *_):
    machine.mem_write(at, bytes(120))
    write(at, "3f14I", map_pose["x"]-map_pose["delta"], map_pose["y"], map_pose["yaw"],
          map_pose["stamp"], 0, 1, 1, 0, 0, 0, 1, 1, 2, 0, NOW, 2, 1)

def read_heading(at, *_):
    write(at, "6I2f", 1, hwt["stamp"], hwt["angle_stamp"] or hwt["stamp"],
          hwt["rate_stamp"] or hwt["stamp"], 1, 3,
          hwt["yaw"], hwt["rate"])
    return 1

def submit(run, session, generation, due):
    sp = machine.reg_read(arm.UC_ARM_REG_SP)
    commands, = read(sp, "I")
    wheels = [read(commands+i*4, "BBH") for i in range(4)]
    assert [item[0] for item in wheels] == [1, 2, 3, 4]
    batches.append((run, session, generation, due, [rpm if direction==directions[i] else -rpm
                   for i, (_, direction, rpm) in enumerate(wheels)]))
    return 1

def request_stop(*_):
    stop_requests.append(True)
    return 1

hook("xTaskGetTickCount", lambda *_: NOW)
hook("vPortEnterCritical", lambda *_: None)
hook("vPortExitCritical", lambda *_: None)
hook("BootReady_BeepStep", lambda *_: None)
hook("ChassisAuto_Zone2Read", read_can)
hook("ChassisAuto_Zone2SubmitAt", submit)
hook("ChassisAuto_RequestStop", request_stop)
hook("AppOdometry_ReadMap", read_map)
hook("App_HeadingSourceRead", read_heading)
hook("Zone2NavSchedule_Poll", lambda *_: ACTIVE)
hook("Zone2NavSchedule_Abort", lambda *_: None)
hook("RadarZoneSwitch_Unlock", lambda *_: None)

def fixture(phase=SECTION_ZERO, *, delta=4.0, live_yaw=3.0, odom_yaw=-3.0,
            turn_marker=STATIONARY_TURN, terminal_line=0, terminal_turn=0, radar=True,
            line_kind=LINE, successor_kind=TURN, leg=1):
    can.update(session=SESSION, generation=GENERATION, ack=15, tx=15, mask=15,
               zero_ack=ZERO_ACK, confirmed=0, ready=1, wheel_ms=[1870, 1910, 1940, 1970], rpm=[0]*4)
    can["last_reply"]=ZERO_ACK
    map_pose.update(delta=delta, yaw=odom_yaw, stamp=NOW, x=1000.0, y=1000.0)
    hwt.update(yaw=live_yaw, stamp=NOW-25, rate=0.0, angle_stamp=0, rate_stamp=0)
    batches.clear()
    stop_requests.clear()
    machine.mem_write(schedule, bytes(symbols["s_schedule"][2]))
    write(schedule, "B", ACTIVE)
    write(schedule+SCHEDULE_LEG, "I", leg)
    write(schedule+SCHEDULE_ROUTE_VISITED, "I", 1 if radar else 0)
    machine.mem_write(trajectory, bytes(symbols["s_trajectory"][2]))
    write(trajectory, "3If", 2, 2880, 2, math.pi/2)
    write(trajectory+16, "4IfI", 800, 0, 1, terminal_line, 0.0, 0)
    write(trajectory+40, "4IfI", 2080, 1, 1, terminal_turn, math.pi/2, turn_marker)
    write(trajectory+SPAN_BASE, "3I10f", 800, line_kind, 0, 900.0, 1000.0, 1000.0,
          1000.0, 0.0, 200.0, 0.0, 0.30, 0.30, 0.0)
    write(trajectory+SPAN_BASE+SPAN_SIZE, "3I4f", 2080, successor_kind, 0,
          1000.0, 1000.0, 0.0, math.pi/2)
    put("s_section", 0)
    put("s_section_ms", END-800)
    put("s_generation", GENERATION)
    put("s_power_epoch", EPOCH)
    put("s_zone_locked", 1)
    put("s_primed", 0)
    put("s_endpoint_recovery", 0)
    put("s_radar_stow_requested", 1)
    put("s_radar_first_motion_pending", 0)
    put("g_zone2_phase", phase)
    put("g_zone2_fault", 0)
    if not original:
        put("s_line_zero_pending", int(phase==SECTION_ZERO))
        put("s_line_zero_ack_ms", 0)
    machine.mem_write(symbols["s_correction"][0], bytes(12))
    write(session_variable, "I", SESSION)

def step():
    call("zone2_step")

def output():
    assert len(batches)==1, batches
    assert batches[0][:4] == (1, SESSION, can["generation"]+1, DUE), batches
    return batches[0][-1]

def pure_yaw():
    left, right, front_left, front_right = output()
    return left < 0 < right and left == front_left == -right == -front_right

def stay_zero():
    return get("s_section")==0 and get("g_zone2_phase")==SECTION_ZERO and output()==[0]*4

def xy_only():
    left, right, front_left, front_right = output()
    return min(left, right) > 0 and left == front_right and right == front_left

fixture()
step()
if original:
    check("stall reference from before the fast handoff waits for legacy confirmation", stay_zero())
else:
    check("matching zero ACK and one new zero sample per wheel start pure spin at the next batch",
          pure_yaw() and get("s_section")==1 and get("g_zone2_phase")==TRACK and
          get("s_section_ms")==DUE and not stop_requests)
    ccw_first = output()

    fixture(delta=-5.0, live_yaw=88.0, odom_yaw=89.0)
    write(trajectory+16+16, "f", math.pi/2)
    write(trajectory+SPAN_BASE+48, "f", math.pi/2)
    write(trajectory+40+16, "f", 0.0)
    write(trajectory+SPAN_BASE+SPAN_SIZE+20, "2f", math.pi/2, -math.pi/2)
    step()
    observed_cw = output()
    left, right, front_left, front_right = observed_cw
    check("live +88 deg turns clockwise directly to 0 deg at -5 mm by using a pure wheel pattern",
          left > 0 > right and left == front_left == -right == -front_right and get("s_section")==1)

    fixture()
    can["zero_ack"]=ZERO_ACK-100
    can["wheel_ms"][0]=ZERO_ACK
    step()
    check("an older already-zero ACK cannot qualify a wheel for the deliberate zero",
          stay_zero() and get("s_line_zero_ack_ms")==ZERO_ACK)
    can.update(generation=GENERATION+1,last_reply=1990,wheel_ms=[1870,1910,1940,1970])
    batches.clear()
    step()
    check("repeated zero preserves the first deliberate ACK anchor and allows the next pure turn",
          pure_yaw() and get("s_line_zero_ack_ms")==ZERO_ACK and get("s_section")==1)

    fixture(phase=TRACK, delta=0.0, live_yaw=18.0)
    put("s_section_ms", NOW-800+1)
    step()
    check("fresh pose one millisecond before reference end cannot queue the next turn",
          get("s_section")==0 and get("g_zone2_phase")==TRACK and len(batches)==1)

    fixture(terminal_turn=1)
    step()
    check("a marked terminal successor retains the ordinary gate",stay_zero())


    fixture(delta=5.0, live_yaw=-3.0, odom_yaw=15.0)
    step()
    check("5 mm is inclusive and the turn responds to HWT with the opposite old-yaw residual",
          pure_yaw() and abs(output()[0])>abs(ccw_first[0]))

    fixture(phase=TRACK, delta=4.0, live_yaw=18.0)
    step()
    check("end of line in the 5 mm budget asks for an explicit zero instead of old-heading correction",
          stay_zero() and get("s_generation")==GENERATION+1)

    fixture(phase=TRACK, delta=6.0, live_yaw=18.0)
    step()
    check("line beyond 5 mm sends only bounded XY correction with no old-yaw term",
          xy_only() and get("g_zone2_phase")==TRACK and get("s_section")==0)

    fixture(delta=6.0, live_yaw=-18.0)
    step()
    check("measured drift outside budget during the wait returns to XY-only correction", xy_only() and
          get("g_zone2_phase")==TRACK and get("s_section")==0)

    fixture(line_kind=S_LINE)
    step()
    check("S-line endpoint admits the same direct turn", pure_yaw())

    for label,key,value in [
        ("last wheel still moving", "rpm", [0, 0, 0, 1]),
        ("last wheel sample equal to ACK", "wheel_ms", [1870, 1910, 1940, ZERO_ACK]),
        ("last wheel sample older than ACK", "wheel_ms", [1870, 1910, 1940, ZERO_ACK-1]),
        ("wheel sample older than the 130 ms window", "wheel_ms", [1869, 1910, 1940, 1970]),
    ]:
        fixture()
        can[key]=value
        step()
        check(label+" keeps the line stopped",stay_zero())

    fixture()
    hwt["rate"]=1.501
    step()
    check("angular coast above the existing 1.5 deg/s limit keeps the line stopped",stay_zero())

    fixture()
    map_pose["stamp"]=END-1
    step()
    check("old map pose before reference end cannot start turn", get("s_section")==0 and not batches and
          get("g_zone2_phase")==FAILED and get("g_zone2_fault")==5)

    for label,key,value in [
        ("partial ACK mask","ack",7), ("partial TX complete mask","tx",7),
        ("foreign generation","generation",GENERATION-1), ("another session","session",SESSION+1),
    ]:
        fixture()
        can[key]=value
        step()
        check(label+" fails through the existing backend fault and never queues turn",
              not batches and get("g_zone2_phase")==FAILED and get("g_zone2_fault")==4)

    fixture()
    can["ready"]=0
    step()
    check("uncommitted batch leaves no next command",not batches and get("s_section")==0)

    fixture()
    can["mask"]=14
    step()
    check("missing wheel cannot enable turn",not batches and get("g_zone2_phase")==FAILED and
          get("g_zone2_fault")==5)

    fixture()
    hwt["stamp"]=NOW-120
    step()
    check("stale HWT cannot enable turn",not batches and get("g_zone2_phase")==FAILED and
          get("g_zone2_fault")==5)

    for key in ("angle_stamp", "rate_stamp"):
        fixture()
        can["last_reply"]=NOW-50
        can["wheel_ms"]=[NOW-45, NOW-35, NOW-25, NOW-15]
        hwt[key]=can["last_reply"]
        step()
        check(key+" equal to deliberate ACK is fresh but cannot release the fast turn",stay_zero())

    fixture(turn_marker=0)
    step()
    check("unmarked successor retains ordinary two-sample confirmation",stay_zero())

    fixture(radar=False, turn_marker=0)
    step()
    check("ordinary routes use the legacy gate",stay_zero())

    fixture(terminal_line=1, delta=0.0, live_yaw=0.0, odom_yaw=0.0)
    step()
    check("radar terminal station keeps its existing STOP path",not batches and stop_requests and
          get("g_zone2_phase")==STOP)

    fixture(leg=7, delta=0.0, live_yaw=90.0, odom_yaw=90.0, terminal_turn=1)
    map_pose.update(x=150.0, y=150.0)
    write(schedule+SCHEDULE_START_ID, "B", 2)
    write(trajectory+40, "I", 300)
    write(trajectory+SPAN_BASE+SPAN_SIZE, "3I4f", 300, TURN, 0, 150.0, 150.0, 0.0, math.pi/2)
    put("s_section", 1)
    put("s_section_ms", END-300)
    step()
    check("actual marked final return section at the parking pose still requests STOP",
          not batches and stop_requests and get("g_zone2_phase")==STOP)

    fixture(phase=TRACK, delta=0.0, live_yaw=90.0, odom_yaw=90.0, turn_marker=0, leg=0)
    write(trajectory+SPAN_BASE+12, "10f", 1200.0, 180.0, 1200.0, 650.0, 0.0, 400.0, 0.0,
          0.30, 0.30, math.pi/2)
    write(schedule+SCHEDULE_ROUTE_POINTS, "4f", 1200.0, 180.0, 1200.0, 350.0)
    write(schedule+SCHEDULE_QR_EDGE, "B", 1)
    put("s_section_ms", NOW-350)
    put("s_qr_window_open", 0)
    put("s_qr_window_known", 0)
    write(symbols["g_zone2_qr_cross_ms"][0], "2I", 0, 0)
    map_pose.update(x=1200.0, y=349.9)
    step()
    check("legacy QR crossing remains closed below Y=350 mm and keeps TRACK",
          read(symbols["g_zone2_qr_cross_ms"][0], "I")[0]==0 and get("g_zone2_phase")==TRACK)
    can["generation"]+=1
    batches.clear()
    map_pose.update(y=350.0)
    step()
    check("legacy QR crossing records Y=350 mm under live motion without a STOP",
          read(symbols["g_zone2_qr_cross_ms"][0], "I")[0]==NOW and get("g_zone2_phase")==TRACK and
          len(batches)==1 and not stop_requests)

report = {"image": str(image), "sha256": hashlib.sha256(binary).hexdigest(), "checks": checks,
          "scope": "Linked Cortex-M4 navigation, feedback calculation, and turn command. CAN and sensor snapshots stubbed.",
          "hardware_accessed": False}
if not original:
    report["signed_driver_commands"] = {
        "wheel_order": ["left rear", "right rear", "left front", "right front"],
        "+88_to_0": observed_cw,
        "+3_to_90": ccw_first,
    }
name = "fast-turn-baseline.json" if original else "fast-turn-arm.json"
(root/name).write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
print(f"PASS {len(checks)} assertions for {name}")

