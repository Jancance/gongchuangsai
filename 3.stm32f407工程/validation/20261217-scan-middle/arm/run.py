from pathlib import Path
import hashlib
import json
import re
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET

out = Path(__file__).resolve().parent
repo = Path(r"D:\Desktop") / "\u5de5\u521b\u8d5b"
firmware = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else out.parent / "gongxun-f407-radar-candidate"
user = firmware / "CHASSIS/USER"
arm = Path(r"D:\Keil_v5\ARM\arm5_compiler\Bin")
stubs = out / "stubs"
stubs.mkdir(exist_ok=True)
(stubs / "FreeRTOS.h").write_text("#pragma once\n", encoding="ascii")
includes = [
    stubs, user, firmware / "USER", firmware / "CHASSIS/CORE",
    firmware / "CHASSIS/StdPeriph_Driver/inc", firmware / "CHASSIS/FreeRTOS/include",
    firmware / "CHASSIS/HARDWARE/RADAR_V6",
]
defines = [
    "STM32F40_41xxx", "USE_STDPERIPH_DRIVER", "APP_MOTOR_OFFLINE_ONLY=0",
    "VEHICLE_SPEED_TRIAL160_MODE=0", "APP_CONTINUOUS_MAP_ENABLE=1",
    "APP_ZONE2_NAV_ENABLE=1", "APP_ZONE2_NAV_MOTION_ENABLE=1",
    "APP_ZONE2_MISSION_ENABLE=1", "APP_ZONE2_POSE_TRACE_ENABLE=1",
    "APP_ZONE2_RADAR_NAV_ENABLE=1", "ZDT_EMM_SETTINGS_CONFIRMED=1",
]
sources = [out / "unit.c", *(user / name for name in (
    "fusion_motion.c", "chassis_odometry.c", "chassis_kinematics.c",
    "zone2_nav_path.c", "field_map.c",
    "fusion_reference.c", "zone2_motion_reference.c", "zone2_nav_schedule.c",
))]
app_handoff = "--app-handoff" in sys.argv[2:]
if app_handoff:
    target = ET.parse(firmware / "gongxun-f407.uvprojx").find("./Targets/Target")
    compiler = target.find("./TargetOption/TargetArmAds/Cads/VariousControls")
    includes = [firmware / path for path in compiler.findtext("IncludePath").split(";")]
    defines = compiler.findtext("Define").split(",") + ["COMPETITION_HANDOFF_CASES=1"]
    sources += [out / "handoff_cases.c", user / "heading_controller.c", user / "zone2_nav_schedule.c"]
target = ET.parse(firmware / "gongxun-f407.uvprojx").find("./Targets/Target")
compiler = target.find("./TargetOption/TargetArmAds/Cads/VariousControls")
includes = [firmware / path for path in compiler.findtext("IncludePath").split(";")]
defines = compiler.findtext("Define").split(",")
commands = []

def run(parts):
    result = subprocess.run([str(x) for x in parts], cwd=out, capture_output=True,
                            text=True, errors="replace")
    commands.append({"command": [str(x) for x in parts], "exit_code": result.returncode,
                     "stdout": result.stdout, "stderr": result.stderr})
    (out / "commands.json").write_text(json.dumps(commands, indent=2), encoding="utf-8")
    if result.returncode:
        raise SystemExit(result.stdout + result.stderr)
    return result.stdout

objects = []
for source in sources:
    obj = source.with_suffix(".o").name
    run([arm / "armcc.exe", "--cpu", "Cortex-M4", "--c99", "--split_sections", "-O1",
         *["-D" + d for d in defines], *[str(i) for p in includes for i in ("-I", p)],
         "-c", source, "-o", obj])
    objects.append(obj)

(out / "unit.sct").write_text(
    "LR_ROM 0x08000000 0x00100000 { ER_ROM 0x08000000 0x00100000 "
    "{ unit.o (i.test_entry, +First) *(+RO) } RW_RAM 0x20000000 0x00020000 { *(+RW,+ZI) } }\n",
    encoding="ascii")
unused_hardware = ["--unresolved=unexpected_hardware_call"] if app_handoff else []
run([arm / "armlink.exe", "--entry", "test_entry", "--scatter", "unit.sct", *objects,
     *unused_hardware, "--library_type=microlib", "-o", "unit.axf"])
symbols = run([arm / "fromelf.exe", "--text", "-s", "unit.axf"])

def address(name):
    return int(re.search(r"\b" + name + r"\s+(0x[0-9a-fA-F]+)", symbols)[1], 16)

sys.path.insert(0, str(repo / "\u5de5\u521b\u8d5b/tmp/position_alignment_deps"))
import unicorn
from unicorn import arm_const

program = (out / "unit.axf").read_bytes()
header = struct.unpack_from("<16sHHIIIIIHHHHHH", program)
machine = unicorn.Uc(unicorn.UC_ARCH_ARM, unicorn.UC_MODE_THUMB | unicorn.UC_MODE_MCLASS)
machine.mem_map(0x08000000, 0x100000)
machine.mem_map(0x20000000, 0x20000)
for i in range(header[10]):
    kind, offset, virtual, _, length, _, _, _ = struct.unpack_from(
        "<IIIIIIII", program, header[5] + i * header[9])
    if kind == 1 and length:
        machine.mem_write(virtual, program[offset:offset + length])

stop = 0x080FF000
machine.reg_write(arm_const.UC_ARM_REG_SP, 0x2001FFF0)
machine.reg_write(arm_const.UC_ARM_REG_LR, stop | 1)
machine.emu_start(address("test_entry") | 1, stop, count=100000000)

def value(name):
    return struct.unpack("<I", machine.mem_read(address(name), 4))[0]

files = sources + [user / name for name in ("fusion_motion.h", "chassis_odometry.h",
         "zone2_motion_reference.h", "zone2_nav_schedule.h", "zone2_nav_path.h", "fusion_reference.h", "app_config.h")]
if app_handoff:
    radar = firmware / "CHASSIS/HARDWARE/RADAR_V6"
    files += [user / "app_zone2.c", radar / "radar_client.c", radar / "radar_observer.c"]
report = {
    "scope": ("competition app handoffs and radar/QR trajectory" if app_handoff else
              "trusted radar waypoints, applicable corner turns, QR and motion reference") + " on Cortex-M4 emulation",
    "checks": value("checks"),
    "failures": value("failures"),
    "first_failure": value("first_failure"),
    "completed": machine.reg_read(arm_const.UC_ARM_REG_PC) == stop,
    "hardware_accessed": False,
    "source_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                      for p in files},
    "compiled_unit_sha256": hashlib.sha256(program).hexdigest(),
}
report["failure_lines"]=list(struct.unpack("<"+"I"*value("failures"),machine.mem_read(address("failure_lines"),4*value("failures"))))
report["diagnostics"]=list(struct.unpack("<"+"I"*value("di"),machine.mem_read(address("diag"),4*value("di"))))
report["qr_nearest_10ms_samples"]=list(struct.unpack("<16f",machine.mem_read(address("qr_metrics"),64)))
report["qr_pass_metrics"]=list(struct.unpack("<40f",machine.mem_read(address("qr_pass_metrics"),160)))
report["sweep_fallback_masks"]=list(struct.unpack("<4I",machine.mem_read(address("sweep_masks"),16)))
report["resume_metrics"]=list(struct.unpack("<20f",machine.mem_read(address("resume_metrics"),80)))
report["resume_stops"]=list(struct.unpack("<48f",machine.mem_read(address("resume_stops"),192)))
result_name = "handoff_result.json" if app_handoff else "result.json"
(out / result_name).write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
print(json.dumps(report))
assert report["completed"] and report["checks"] and not report["failures"]
