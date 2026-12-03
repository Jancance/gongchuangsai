
"""Execute the linked Integrated image's navigation routines in Cortex-M4 Unicorn."""

import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess
import sys

repo = Path(r"D:\Desktop") / "\u5de5\u521b\u8d5b"
sys.path.insert(0, str(repo / "\u5de5\u521b\u8d5b/tmp/position_alignment_deps"))
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn import arm_const as arm

root = Path(__file__).resolve().parent
image = Path(sys.argv[1]) if len(sys.argv)>1 else root / (
    "gongxun-f407/Objects/Vehicle_Integrated/Vehicle_Integrated.axf")
binary = image.read_bytes()
listing = subprocess.check_output(
    [r"D:\Keil_v5\ARM\arm5_compiler\Bin\fromelf.exe", "--text", "-s", str(image)],
    text=True, errors="replace")
symbols = {}
for name, address, kind, length in re.findall(
        r"^\s*\d+\s+([\w.]+)\s+(0x[\da-fA-F]+)\s+\w+\s+\d+\s+"
        r"(Code|Data)\s+\w+\s+(0x[\da-fA-F]+)\s*$", listing, re.MULTILINE):
    symbols[name] = (int(address, 16), kind, int(length, 16))
header = struct.unpack_from("<16sHHIIIIIHHHHHH", binary)
runtime_entry = int(re.search(r"\b__rt_entry\s+(0x[\da-fA-F]+)", listing)[1], 16) & ~1
stop, stack = 0x080FF000, 0x2001FF00
machine = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
machine.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_M4)
for base, size in [(0x08000000, 0x100000), (0x10000000, 0x10000), (0x20000000, 0x20000)]:
    machine.mem_map(base, size)
for i in range(header[10]):
    kind, offset, _, at, size, *_ = struct.unpack_from(
        "<IIIIIIII", binary, header[5] + i * header[9])
    if kind == 1 and size:
        machine.mem_write(at, binary[offset:offset + size])
machine.reg_write(arm.UC_ARM_REG_SP, stack)
machine.emu_start(symbols["__scatterload_rt2"][0] | 1, runtime_entry, count=1000000)
assert machine.reg_read(arm.UC_ARM_REG_PC) == runtime_entry
machine.reg_write(arm.UC_ARM_REG_C1_C0_2, 0xF00000)
machine.reg_write(arm.UC_ARM_REG_FPEXC, 0x40000000)

checks = []
def check(name, condition):
    assert condition, name
    checks.append(name)

def write(at, fmt, *fields):
    machine.mem_write(at, struct.pack("<"+fmt, *fields))

def read(at, fmt):
    fmt="<"+fmt
    return struct.unpack(fmt, machine.mem_read(at, struct.calcsize(fmt)))

def call(name, *args, floats=()):
    for reg, value in zip((arm.UC_ARM_REG_R0,arm.UC_ARM_REG_R1,arm.UC_ARM_REG_R2,arm.UC_ARM_REG_R3),args):
        machine.reg_write(reg, value)
    for index, value in enumerate(floats):
        machine.reg_write(getattr(arm,f"UC_ARM_REG_S{index}"), struct.unpack("<I",struct.pack("<f",value))[0])
    if len(args)>4:
        write(stack,"I"*(len(args)-4),*args[4:])
    machine.reg_write(arm.UC_ARM_REG_SP,stack)
    machine.reg_write(arm.UC_ARM_REG_LR,stop|1)
    machine.emu_start(symbols[name][0]|1,stop,count=3000000)
    assert machine.reg_read(arm.UC_ARM_REG_PC)==stop,name
    return machine.reg_read(arm.UC_ARM_REG_R0)

# Synthetic reference with real data layout. The production AXF computes the exit.
ref = symbols["s_trajectory"][0]
assert symbols["s_trajectory"][2]==0x13e4
write(ref,"IIII",2,2080,2,0)
write(ref+16,"IIIIfI",2080,0,1,0,1.5707963268,3)
write(ref+808,"IIIffff",2080,2,0,350.0,2050.0,0.0,1.5707963268)
for live, rate, expected in [(89.0,1.5,1),(88.99,1.5,0),(89.0,1.51,0),
                              (91.0,-1.5,1),(91.01,-1.5,0)]:
    got=call("Zone2MotionReference_CanRollFromTurn",ref,0,floats=(368.0,2055.0,live,82.0,rate))
    check(f"yaw exit live={live} rate={rate}, expected={expected}",got==expected)

# Negative XY residual, previous nonzero correction and nonzero hypothetical feed all exercise
# the in-place suppression. Then the same measured position exercises the retained XY gain.
feedback, batch = 0x20019000, 0x20019200
write(feedback,"30fI2f4I", 240,440,1.5707963268, 230,445,1.5, 7,-4,0,
      *([240,440]*4), *([248,446]*4), *([0]*4), 0, 0, .2, 1.5, 1, 0, 0, 1)
check("in-place feedback succeeds",call("FusionMotion_FeedbackBatch",feedback,batch)==1)
check("committed residual and slot displacement cause no XY in a planned stationary turn",
      read(batch,"2f")== (0.0,0.0))
wheels=read(batch+12,"4f")
check("stationary reference emits pure rotation wheel pattern",
      all(abs(abs(w)-abs(wheels[0]))<.01 for w in wheels) and min(wheels)<0<max(wheels))
write(feedback+144,"I",0)
check("ordinary feedback succeeds",call("FusionMotion_FeedbackBatch",feedback,batch)==1)
check("ordinary XY compensation remains 1.4/s",read(batch,"2f")== (14.0,-7.0))

# Check real path admission and the computed waypoints from the fully linked image.
map_at,leg,reply,geometry,route,plan = [
    0x20019300,0x20019340,0x20019380,0x20019400,0x20019500,0x20019A00]
identity = struct.pack("<5I3Bx",21,17,2,5,4,2,1,2)
machine.mem_write(map_at,identity+struct.pack("<IB3x",0x1ffffff,1))
write(leg,"BB2xff",0,20,90,90)
wire = struct.pack("<HBBBB24s",33,0,0,20,1,bytes([20]))
status = struct.pack("<IIIBBBBB3x",1,8,0,1,1,0,0,0)
machine.mem_write(reply,identity+wire+b"\0\0"+status)
write(geometry,"17fI8f",283,254,5,1,5,5,2,1.5,90,90,2500,1,40,.05,640,20,5,200,
      0,0,0,150,150,350,2050,2000)
check("current successful route accepts occupied wire start/goal/intervening cells",
      call("Zone2NavPath_PrepareRadarLeg",map_at,leg,3,reply,geometry,route,plan)==0)
check("dock connector retains the direct west waypoint link",
      read(plan+36,"I")==(2,) and read(plan+128,"4f")== (350,240,350,2050))
write(reply+16,"I",5)
check("stale scan identity still rejects the path",
      call("Zone2NavPath_PrepareRadarLeg",map_at,leg,3,reply,geometry,route,plan)==3)
write(reply+16,"I",4)
write(reply+26,"B",4)
check("radar status failure still rejects the path",
      call("Zone2NavPath_PrepareRadarLeg",map_at,leg,3,reply,geometry,route,plan)==4)

report = {"image": str(image.resolve()), "image_sha256": hashlib.sha256(binary).hexdigest(),
          "target": "Vehicle_Integrated", "checks": len(checks), "passed": checks,
          "scope": "direct calls to the linked image after scatter-load, synthetic RAM fixtures",
          "hardware_accessed": False}
(root/"integrated-arm-replay.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
print(f"PASS {len(checks)} assertions for linked Integrated AXF")

