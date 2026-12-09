from pathlib import Path
import json
import re
import struct
import subprocess
import sys
import tempfile

repo = Path.cwd()
folder = Path(__file__).resolve().parent
fw = folder / "3.stm32f407工程"
source = fw / "CHASSIS/USER"
arm = Path(r"D:/Keil_v5/ARM/arm5_compiler/Bin")
sys.path.insert(0, str(repo / "工创赛/tmp/position_alignment_deps"))
import unicorn as uc
from unicorn import arm_const as reg

defines = "STM32F40_41xxx USE_STDPERIPH_DRIVER APP_MOTOR_OFFLINE_ONLY=0 APP_CONTINUOUS_MAP_ENABLE=1 APP_ZONE2_NAV_ENABLE=1 APP_ZONE2_NAV_MOTION_ENABLE=1 APP_ZONE2_MISSION_ENABLE=1"
incs = [source, fw / "CHASSIS/SYSTEM/WATCHDOG", fw / "USER", fw / "CHASSIS/CORE", fw / "CHASSIS/StdPeriph_Driver/inc"]
with tempfile.TemporaryDirectory(prefix="rtr-arm-") as tmp:
    out = Path(tmp)
    files = [folder / "arm_unit.c", *(fw / "CHASSIS/StdPeriph_Driver/src" / (name + ".c") for name in ("stm32f4xx_rcc", "stm32f4xx_iwdg", "stm32f4xx_dbgmcu"))]
    objects = []
    for src in files:
        name = src.stem + ".o"
        subprocess.run([arm / "armcc.exe", "--cpu", "Cortex-M4", "--c99", "--split_sections", "-O1",
                        *("-D" + d for d in defines.split()), *("-I" + str(p) for p in incs),
                        "-c", src, "-o", name], cwd=out, check=True)
        objects.append(name)
    (out / "unit.sct").write_text("LR_ROM 0x08000000 0x00100000 { ER_ROM 0x08000000 0x00100000 { arm_unit.o (i.test_entry, +First) *(+RO) } RW_RAM 0x20000000 0x00020000 { *(+RW,+ZI) } }")
    subprocess.run([arm / "armlink.exe", "--entry", "test_entry", "--scatter", "unit.sct",
                    *objects, "--library_type=microlib", "-o", "unit.axf"], cwd=out, check=True)
    blob = (out / "unit.axf").read_bytes()
    symbols = subprocess.check_output([arm / "fromelf.exe", "--text", "-s", "unit.axf"],
                                      cwd=out, text=True, errors="replace")
header = struct.unpack_from("<16sHHIIIIIHHHHHH", blob)
def address(name):
    return int(re.search(r"\b" + name + r"\s+(0x[0-9a-fA-F]+)", symbols)[1], 16)
cpu = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB | uc.UC_MODE_MCLASS)
cpu.mem_map(0x08000000, 0x100000)
cpu.mem_map(0x20000000, 0x20000)
cpu.mem_map(0x40000000, 0x30000)
for i in range(header[10]):
    kind, offset, addr, _, size, _, _, _ = struct.unpack_from("<IIIIIIII", blob, header[5] + i * header[9])
    if kind == 1 and size:
        cpu.mem_write(addr, blob[offset:offset + size])
stop = 0x080ff000
cpu.reg_write(reg.UC_ARM_REG_SP, 0x2001fff0)
cpu.reg_write(reg.UC_ARM_REG_LR, stop | 1)
cpu.emu_start(address("test_entry") | 1, stop, count=2000000)
report = {n: struct.unpack("<I", cpu.mem_read(address(n), 4))[0]
          for n in ("checks", "failures", "first_failure")}
report["completed"] = cpu.reg_read(reg.UC_ARM_REG_PC) == stop
print(json.dumps(report))
(folder / "arm_result.json").write_text(json.dumps(report, indent=2) + "\n")
if not report["completed"] or report["failures"] or not report["checks"]:
    raise SystemExit(1)
