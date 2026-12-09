
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess
import sys

repo = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(repo / "\u5de5\u521b\u8d5b/tmp/position_alignment_deps"))
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB, UC_HOOK_CODE
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
                               UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_SP)

image = Path(sys.argv[1]).resolve()
binary = image.read_bytes()
listing = subprocess.check_output(
    [r"D:\Keil_v5\ARM\arm5_compiler\Bin\fromelf.exe", "--text", "-s", str(image)],
    text=True, errors="replace")
symbols = {}
for name, address, kind, length in re.findall(
        r"^\s*\d+\s+([\w.]+)\s+(0x[\da-fA-F]+)\s+\w+\s+\d+\s+"
        r"(Code|Data)\s+\w+\s+(0x[\da-fA-F]+)\s*$", listing, re.MULTILINE):
    symbols[name] = (int(address, 16), kind, int(length, 16))

# Load the Flash image, then run Keil's scatter loader to restore compressed RAM.
header = struct.unpack_from("<16sHHIIIIIHHHHHH", binary)
runtime_entry = int(re.search(r"\b__rt_entry\s+(0x[\da-fA-F]+)", listing)[1], 16) & ~1
regions = [(0x08000000, 0x100000), (0x10000000, 0x10000), (0x20000000, 0x20000)]
stop = 0x080FF000
checks = []

class Replay:
    def __init__(self, tick=156600):
        self.machine = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.tick = tick
        self.pwm = []
        self.feed = 0
        self.power = []
        self.failures = []
        self.hooks = {
            "xTaskGetTickCount": lambda _: self.tick,
            "vPortEnterCritical": lambda _: 0,
            "vPortExitCritical": lambda _: 0,
            "CarrierPwm_Write": self.write_pwm,
            "Low_Fail": lambda value: self.failures.append(value) or 0,
            "Power_Enable": lambda _: self.power.append(1) or 0,
            "Power_Disable": lambda _: self.power.append(0) or 0,
            "Watchdog_Feed": self.feed_watchdog,
        }
        for base, size in regions:
            self.machine.mem_map(base, size)
        for i in range(header[10]):
            kind, offset, _, at, size, *_ = struct.unpack_from(
                "<IIIIIIII", binary, header[5] + i * header[9])
            if kind == 1 and size:
                self.machine.mem_write(at, binary[offset:offset + size])
        self.machine.reg_write(UC_ARM_REG_SP, 0x2001FF00)
        self.machine.emu_start(symbols["__scatterload_rt2"][0] | 1, runtime_entry, count=1000000)
        assert self.machine.reg_read(UC_ARM_REG_PC) == runtime_entry
        for name, callback in self.hooks.items():
            address = symbols[name][0] & ~1
            self.machine.mem_write(address, b"\x70\x47")  # bx lr
            self.machine.hook_add(UC_HOOK_CODE, self.stub, callback, address, address)

    def write_pwm(self, value):
        self.pwm.append(value)
        return 1

    def feed_watchdog(self, _):
        self.feed += 1
        return 0

    def stub(self, machine, address, size, callback):
        machine.reg_write(UC_ARM_REG_R0, callback(machine.reg_read(UC_ARM_REG_R0)))

    def set(self, name, value):
        address, kind, size = symbols[name]
        assert kind == "Data" and size in (1, 4), name
        self.machine.mem_write(address, value.to_bytes(size, "little"))

    def get(self, name):
        address, kind, size = symbols[name]
        assert kind == "Data" and size in (1, 4), name
        return int.from_bytes(self.machine.mem_read(address, size), "little")

    def set_many(self, **values):
        for name, value in values.items():
            self.set(name, value)

    def set_array(self, name, values):
        address, kind, size = symbols[name]
        data = struct.pack("<" + "I" * len(values), *values)
        assert kind == "Data" and len(data) <= size
        self.machine.mem_write(address, data)

    def call(self, name, *args):
        for reg, value in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2), args):
            self.machine.reg_write(reg, value)
        self.machine.reg_write(UC_ARM_REG_SP, 0x2001FF00)
        self.machine.reg_write(UC_ARM_REG_LR, stop | 1)
        self.machine.emu_start(symbols[name][0] | 1, stop, count=100000)
        assert self.machine.reg_read(UC_ARM_REG_PC) == stop, name
        return self.machine.reg_read(UC_ARM_REG_R0)

def check(name, condition):
    assert condition, name
    checks.append(name)

unit = Replay()
unit.set_many(g_region_departure_ms=155801)
for elapsed, expected in [(799, 0), (800, 0), (9999, 0), (10000, 19)]:
    check(f"prepare at {elapsed} ms",
          unit.call("RM_SourceDepartureTimeout", 155801 + elapsed) == expected)
unit.set_many(g_region_source_departure_nav_begin_ms=158000)
for elapsed, expected in [(0, 0), (1999, 0), (2000, 20)]:
    check(f"first batch at {elapsed} ms",
          unit.call("RM_SourceDepartureTimeout", 158000 + elapsed) == expected)
unit.set_many(g_region_source_departure_first_batch_ms=159000,
              g_region_source_departure_batch_due_ms=159160)
for elapsed, expected in [(-150, 0), (0, 0), (66, 0), (79, 0), (80, 16)]:
    check(f"batch receipt at slot + {elapsed} ms",
          unit.call("RM_SourceDepartureTimeout", 159160 + elapsed) == expected)
unit.set_many(g_region_source_departure_batch_due_ms=5)
check("batch deadline across rollover", unit.call("RM_SourceDepartureTimeout", 85) == 16)
check("future batch before rollover", unit.call("RM_SourceDepartureTimeout", 0xfffffff0) == 0)

# Fixture represents the committed last piece, with an already accepted batch.
for tx, reply, expected, label in [
    (159159, 159165, "ignored", "receipt from before the batch"),
    (159220, 159226, "accepted", "fourth-wheel receipt after the old 800 ms window"),
    (159220, 159240, "late", "callback after departure receipt deadline"),
]:
    unit = Replay(reply)
    unit.set_many(rm_status=1, rm_departing=1, map_ticket=11, g_source_cycle_run=11,
                  g_low_state=1, low_last_piece=1, low_mission_piece=1, g_low_phase=8,
                  g_region_departure_ms=155801, g_region_source_departure_nav_begin_ms=158000,
                  g_region_source_departure_first_batch_ms=159000,
                  g_region_source_departure_batch_due_ms=159160)
    unit.set_array("rm_task", [11, 1, 1, 2, 1, 3, 0, 1, 2, 2, 1, 3])
    unit.call("RegionDispatch_SourceDepartureWheelAck", tx, reply)
    check(label, (bool(unit.pwm), unit.failures, unit.get("g_region_source_departure_ack_ms")) ==
          {"ignored": (False, [], 0), "accepted": (True, [], reply),
           "late": (False, [16], 0)}[expected])
    if expected == "accepted":
        unit.call("RegionDispatch_SourceDepartureWheelAck", tx, reply)
        check("duplicate ACK cannot advance the tray twice", len(unit.pwm) == 1)

for active, arm, fault, state, expected in [
    (0, 1, 0, 0, 1), (0, 1, 0, 9, 1), (0, 0, 0, 0, 0),
    (0, 1, 32, 0, 0), (0, 1, 0, 10, 0), (1, 1, 0, 6, 1),
]:
    unit = Replay()
    unit.set_many(s_primed=1, g_vm_test_request=1, g_chassis_auto_active=active,
                  g_chassis_auto_state=state, g_startup_axes_vm_request=arm, g_safety_fault=fault)
    unit.call("stop_failed_navigation")
    check(f"failure stop active={active} arm={arm} fault={fault} state={state}",
          unit.get("g_vm_test_request") == expected and unit.get("s_primed") == expected)
    if active:
        check("active shutdown requests the actual backend STOP", unit.get("s_stop_due") == 1)

# Healthy CAN report, real stale feedback and task heartbeat loss through Safety_Update.
for mode in ("good", "arm_released", "stale_can", "protection", "stale_task"):
    unit = Replay()
    unit.set_many(s_primed=1, g_vm_test_request=1,
                  g_startup_axes_vm_request=mode != "arm_released",
                  g_safety_ready=1, s_was_ready=1, s_seen_mask=7, s_can_enabled=1,
                  s_can_valid=15, s_can_requested=1, s_can_was_ready=1,
                  s_can_power_tick=unit.tick - 3000,
                  s_can_protect=4 if mode == "protection" else 0)
    safe_ticks = [int(a, 16) for a in re.findall(
        r"^\s*\d+\s+s_last_tick\s+(0x[\da-fA-F]+)\s+Lc\s+\d+\s+Data\s+De\s+0xc\s*$",
        listing, re.MULTILINE)]
    assert len(safe_ticks) == 1
    unit.machine.mem_write(safe_ticks[0], struct.pack("<III", unit.tick - (3000 if mode == "stale_task" else 0),
                                                       unit.tick, unit.tick))
    unit.set_array("s_can_ticks", [unit.tick - (3000 if mode == "stale_can" else 0)] + [unit.tick] * 3)
    unit.call("stop_failed_navigation")
    unit.call("Safety_Update", unit.get("g_vm_test_request"), 1)
    check(f"watchdog and VM path with {mode}", (unit.feed, unit.power[-1], bool(unit.get("g_safety_fault"))) ==
          {"good": (1, 1, False), "arm_released": (1, 0, False), "stale_can": (0, 0, True),
           "protection": (0, 0, True), "stale_task": (0, 0, True)}[mode])
    if mode == "good":
        # FAILED immediately denies the motion slot. Fixture supplies the current map gate.
        current_map = symbols["current_map"][0] & ~1
        unit.machine.mem_write(current_map, b"\x01\x20\x70\x47")
        unit.set_many(g_zone2_phase=7)
        check("failed navigation vetoes speed transmission", unit.call("AppZone2_CanPermit", unit.tick) == 0)

result = {"target": "Vehicle_Integrated", "image_sha256": hashlib.sha256(binary).hexdigest(),
          "checks": len(checks), "passed": checks,
          "stubbed": ["RTOS tick and critical sections", "tray PWM", "Low_Fail endpoint",
                      "VM GPIO", "hardware watchdog", "current map gate for permit check"],
          "hardware_accessed": False}
output = Path(__file__).with_name("arm_replay.json")
output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
print(f"PASS {len(checks)} assertions against the linked Vehicle_Integrated image")
