"""Replay the linked terminal station controller with synthetic sensor/CAN feedback."""

from pathlib import Path
from types import SimpleNamespace
import hashlib
import json
import math
import runpy

root = Path(__file__).resolve().parent
nav = SimpleNamespace(**runpy.run_path(str(root / "fast-turn-arm.py")))
clock = nav.fixture.__globals__
check_count_before = len(nav.checks)
commands = {}
wheel_diameter_mm = nav.read(nav.symbols["g_chassis_geometry"][0], "f")[0]
wheel_mm_s_per_decirpm = math.pi * wheel_diameter_mm / 600.0
moving_feedback = int(2.0 / wheel_mm_s_per_decirpm) + 1


def set_translation(deci_rpm):
    nav.can["rpm"] = [-deci_rpm if direction else deci_rpm for direction in nav.directions]


def station(*, delta=40.0, yaw=2.32, rate=-1.1, speed_decirpm=0,
            phase=nav.TRACK, terminal_turn=False):
    clock.update(NOW=nav.NOW, DUE=nav.DUE)
    nav.fixture(phase=phase, terminal_line=int(not terminal_turn),
                terminal_turn=int(terminal_turn), delta=delta, live_yaw=yaw, odom_yaw=7.0)
    nav.put("s_station_trim_phase", 0)
    nav.can["batch_ready"] = 1
    nav.hwt["rate"] = rate
    set_translation(speed_decirpm)
    if terminal_turn:
        nav.write(nav.trajectory+40, "I", 300)
        nav.write(nav.trajectory+40+16, "f", 0.0)
        nav.write(nav.trajectory+nav.SPAN_BASE+nav.SPAN_SIZE, "3I4f", 300, nav.TURN, 0,
                  1000.0, 1000.0, math.pi/2, -math.pi/2)
        nav.put("s_section", 1)
        nav.put("s_section_ms", nav.END-300)


def observe_ack(*, yaw=None, rate=None, speed_decirpm=0, stale_wheel=False,
                moving_wheel=False, stale_hwt=None, ack_generation_offset=0, ready=True,
                wheel_before_latest_ack=False):
    generation = nav.batches[-1][2]
    previous_due = nav.batches[-1][3]
    now = clock["NOW"] + 80
    ack = previous_due + 20
    assert ack < now
    clock.update(NOW=now, DUE=now+10)
    nav.can.update(generation=generation + ack_generation_offset, last_reply=ack, batch_ready=int(ready),
                   wheel_ms=[ack+5, ack+10, ack+15, ack+20])
    if wheel_before_latest_ack:
        nav.can["wheel_ms"] = [ack-20, ack-15, ack-10, ack-5]
    nav.can["zero_ack"] = ack
    nav.map_pose["stamp"] = now
    nav.hwt.update(stamp=ack+25, angle_stamp=0, rate_stamp=0)
    set_translation(speed_decirpm)
    if stale_wheel:
        nav.can["wheel_ms"][-1] = ack
    if moving_wheel:
        nav.can["rpm"][-1] = 1
    if stale_hwt:
        nav.hwt[stale_hwt] = ack
    if yaw is not None:
        nav.hwt["yaw"] = yaw
    if rate is not None:
        nav.hwt["rate"] = rate
    nav.batches.clear()
    nav.step()


def record(label):
    commands[label] = nav.output()
    return commands[label]


def yaw_only(wheels, sign):
    left, right, front_left, front_right = wheels
    return left * sign > 0 and left == front_left == -right == -front_right


def xy_only(wheels):
    left, right, front_left, front_right = wheels
    max_rpm = math.ceil(30.0 / (10.0 * wheel_mm_s_per_decirpm) * math.sqrt(2.0))
    return min(wheels) > 0 and left == front_right and right == front_left and max(wheels) <= max_rpm


def tracking():
    return nav.get("g_zone2_phase") == nav.TRACK and not nav.stop_requests


def stopped_command():
    return nav.output() == [0] * 4 and tracking()


for terminal_turn in (False, True):
    kind = "turn" if terminal_turn else "line"

    station(speed_decirpm=moving_feedback, terminal_turn=terminal_turn)
    nav.step()
    nav.check(f"{kind}: +2.32 degrees with translation above 2 mm/s sends four zero commands",
              record(kind + "_moving") == [0] * 4 and tracking())

    observe_ack(stale_wheel=True)
    nav.check(f"{kind}: wheel sample equal to zero ACK cannot release yaw", stopped_command())
    observe_ack(moving_wheel=True)
    nav.check(f"{kind}: one fresh wheel still moving prevents yaw", stopped_command())
    observe_ack()
    nav.check(f"{kind}: fresh zero wheels release pure clockwise yaw",
              yaw_only(record(kind + "_quiet_clockwise"), 1) and tracking())

    observe_ack(yaw=1.0, rate=1.5)
    nav.check(f"{kind}: entering the heading window requests zero before XY",
              record(kind + "_after_yaw") == [0] * 4 and tracking())
    observe_ack(yaw=1.0, rate=1.5, moving_wheel=True)
    nav.check(f"{kind}: residual wheel motion prevents XY", stopped_command())
    observe_ack(yaw=1.0, rate=1.5)
    correction = nav.read(nav.symbols["s_proposed"][0], "3f")
    nav.check(f"{kind}: +1 degree and +1.5 deg/s after settled zero permits only bounded XY",
              xy_only(record(kind + "_xy_positive")) and tracking() and
              math.isclose(math.hypot(*correction[:2]), 30.0, abs_tol=1e-5) and correction[2] == 0.0)

    observe_ack(yaw=1.0001, rate=0.0)
    nav.check(f"{kind}: a yaw excursion while trimming XY initiates a new zero gate",
              stopped_command())
    observe_ack(yaw=2.32, rate=0.0, stale_wheel=True)
    nav.check(f"{kind}: a stale wheel prevents the second yaw operation", stopped_command())
    observe_ack(yaw=2.32, rate=0.0)
    nav.check(f"{kind}: the second valid translation stop again allows pure yaw",
              yaw_only(nav.output(), 1) and tracking())

    station(yaw=-2.32, rate=1.1, terminal_turn=terminal_turn)
    nav.step()
    nav.check(f"{kind}: initially quiet outside yaw limits still requests deliberate zero",
              stopped_command())
    observe_ack()
    nav.check(f"{kind}: -2.32 degrees after acknowledged zero sends pure counterclockwise yaw",
              yaw_only(record(kind + "_quiet_counterclockwise"), -1) and tracking())
    observe_ack(yaw=-1.0, rate=-1.5)
    nav.check(f"{kind}: entering the negative heading boundary requests zero before XY",
              stopped_command())
    observe_ack(yaw=-1.0, rate=-1.5)
    nav.check(f"{kind}: -1 degree and -1.5 deg/s after settled zero permits only bounded XY",
              xy_only(record(kind + "_xy_negative")) and tracking())

    for yaw, rate in ((1.0001, 0.0), (-1.0001, 0.0), (0.7, 1.5001), (0.7, -1.5001)):
        station(yaw=yaw, rate=rate, speed_decirpm=moving_feedback, terminal_turn=terminal_turn)
        nav.step()
        nav.check(f"{kind}: error {yaw:+} and rate {rate:+} outside heading gate hold zero while moving",
                  stopped_command())

    station(delta=2.5, yaw=1.0, rate=1.5, terminal_turn=terminal_turn)
    nav.step()
    nav.check(f"{kind}: initial terminal entry requires an acknowledged zero even in the heading window",
              stopped_command())
    observe_ack(yaw=1.0, rate=1.5)
    nav.check(f"{kind}: endpoint at 2.5 mm and 1 degree sends zero before its STOP",
              nav.output() == [0] * 4 and nav.get("g_zone2_phase") == nav.SECTION_ZERO and
              not nav.stop_requests)
    observe_ack(yaw=1.0, rate=1.5)
    nav.check(f"{kind}: acknowledged command at allowed endpoint thresholds requests ordinary STOP",
              not nav.batches and nav.stop_requests == [True] and nav.get("g_zone2_phase") == nav.STOP)

    station(delta=2.51, yaw=0.0, rate=0.0, terminal_turn=terminal_turn)
    nav.step()
    nav.check(f"{kind}: a position-outside endpoint still enters through the zero gate",
              stopped_command())
    observe_ack()
    nav.check(f"{kind}: 2.51 mm residual keeps XY correction active",
              xy_only(nav.output()) and tracking())

station(delta=0.0, yaw=0.7, rate=1.5001, phase=nav.SECTION_ZERO)
nav.step()
nav.check("section zero above the angular rate gate defers terminal STOP",
          nav.output() == [0] * 4 and nav.get("g_zone2_phase") == nav.SECTION_ZERO and
          not nav.stop_requests)

for stale_hwt in ("angle_stamp", "rate_stamp"):
    station()
    nav.step()
    observe_ack(stale_hwt=stale_hwt)
    nav.check(f"HWT {stale_hwt} equal to initial zero ACK cannot release yaw", stopped_command())

station()
nav.step()
observe_ack(ready=False, ack_generation_offset=-1)
nav.check("an uncommitted deliberate zero batch leaves the controller waiting without a new command",
          not nav.batches and tracking())

station()
nav.step()
observe_ack(ack_generation_offset=-1)
nav.check("a ready batch with the wrong ACK generation trips the existing backend fault",
          not nav.batches and nav.get("g_zone2_phase") == nav.FAILED and
          nav.get("g_zone2_fault") == 4)

station()
nav.step()
observe_ack(stale_wheel=True)
nav.check("first deliberate ACK with one equal-age wheel keeps all axes zero", stopped_command())
observe_ack(wheel_before_latest_ack=True)
nav.check("the repeated zero keeps the first deliberate ACK anchor",
          yaw_only(nav.output(), 1) and tracking())

station(yaw=-92.3236083984375, rate=-1.0986328125)
nav.write(nav.trajectory+16+16, "f", -math.pi/2)
nav.write(nav.trajectory+nav.SPAN_BASE+48, "f", -math.pi/2)
nav.step()
nav.check("field HWT angle -92.32 and rate -1.10 at target -90 first send four zero commands",
          record("field_initial") == [0] * 4 and tracking())
observe_ack()
nav.check("field HWT at target -90 needs only a counterclockwise correction after fresh zero",
          yaw_only(record("field_quiet_counterclockwise"), -1) and tracking())

report = {
    "image": str(nav.image.resolve()),
    "image_sha256": hashlib.sha256(nav.binary).hexdigest(),
    "passed": nav.checks[check_count_before:],
    "checks": len(nav.checks) - check_count_before,
    "wheel_command_units": "signed integer RPM in order LR, RR, LF, RF",
    "signed_wheel_commands": commands,
    "moving_wheel_feedback_mm_s": moving_feedback * wheel_mm_s_per_decirpm,
    "scope": "Linked Cortex-M4 Zone 2 navigation with synthetic CAN/odometry/HWT input.",
    "hardware_accessed": False,
}
(root / "station-terminal-arm.json").write_text(
    json.dumps(report, indent=2) + "\n", encoding="utf-8")
print(f"PASS {report['checks']} assertions for station-terminal-arm.json")
