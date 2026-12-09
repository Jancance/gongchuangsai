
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


# Replay the exact returned waypoint IDs and nominal start/end from the recorded Zone 1 run.
map_at, approach, departure, geometry, route, plan = [
    0x20019100,0x20019200,0x20019300,0x20019400,0x20019500,0x20019A00]
identity = struct.pack("<5I3Bx",1,1,2,1,13,1,1,1)
machine.mem_write(map_at,identity+struct.pack("<IB3x",4098,1))
status = struct.pack("<IIIBBBBB3x",1,8,0,1,1,0,0,0)
for choice, sequence, a, b, ids in [(approach,19,4,2,[2]),(departure,20,2,14,[4,14])]:
    wire = struct.pack("<HBBBB24s",sequence,0,a,b,len(ids),bytes(ids))
    machine.mem_write(choice,identity+wire+b"\0\0"+status)
write(geometry,"17fI8f",283,254,5,1,5,5,2,1.5,90,90,2500,1,40,.05,640,20,5,200,
      0,0,0,2250,150,2120,1200,2000)
assert (rc:=call("Zone2NavPath_PrepareQr",map_at,1,approach,departure,geometry,route,plan))==0, rc
ref = symbols["s_trajectory"][0]
assert call("Zone2MotionReference_PrepareRoute",plan,ref,route)==1
count,total,_,_=read(ref,"4I")
result=[]
for s in range(count):
    duration,first,n,terminal,heading,rolling=read(ref+16+24*s,"IIIIfI")
    section=dict(section=s,duration_ms=duration,terminal=terminal,rolling=rolling,spans=[])
    for i in range(first,first+n):
        at=ref+808+68*i
        span_ms,kind,_=read(at,"3I")
        start,end=read(at+12,"2f"),read(at+20,"2f")
        if kind==1:
            end=read(at+52,"2f")
        section["spans"].append(dict(duration_ms=span_ms,kind=kind,start=start,end=end))
    result.append(section)
fault_elapsed=164792-159921
sample=0x2001AF00
positions=[]
for elapsed in [fault_elapsed-160,fault_elapsed-80,fault_elapsed,fault_elapsed+80,result[2]["duration_ms"]]:
    ok=call("Zone2MotionReference_Sample",ref,2,elapsed,sample)
    positions.append((elapsed,ok,read(sample,"3f")))
report=dict(fault_elapsed_ms=fault_elapsed,sections=result,samples=positions)
(root/"fault_route_replay.json").write_text(json.dumps(report,indent=2)+"\n")
print(json.dumps(report))