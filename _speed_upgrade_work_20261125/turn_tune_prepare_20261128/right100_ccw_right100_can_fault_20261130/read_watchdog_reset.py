"""Read the diagnostic candidate's last-reset evidence with a running SWD attach."""
import argparse
import json
from pathlib import Path
import struct
import sys

FIELDS = (
    "checkpoint tick seen_mask app_tick rx_tick key_tick bad_heartbeat "
    "safety_fault safety_ready rtos_fault can_test can_fault can_task_count "
    "vm_request chassis_state chassis_cause zone2_phase link_stage zone2_fault feed_count"
).split()
MAGIC = 0x52545731
RECORD = struct.Struct("<23I")
EVIDENCE_SIZE = 4 + 2 * RECORD.size
CAN_MAGIC = 0x52544331
CAN_RECORD = struct.Struct("<21I")
CAN_FIELDS = (
    "tick power_request_tick reason bad_nodes report_enabled valid_mask fresh_mask qualified_mask "
    "wheel1_status_tick wheel2_status_tick wheel3_status_tick wheel4_status_tick "
    "chassis_active chassis_state chassis_cause chassis_cut_vm zone2_phase link_stage zone2_fault"
).split()


def checksum(data):
    value = 2166136261
    for byte in data:
        value = ((value ^ byte) * 16777619) & 0xffffffff
    return value


def decode_can_fault(raw):
    magic, *values, saved_checksum = CAN_RECORD.unpack(raw)
    if not magic:
        return None
    if magic != CAN_MAGIC or checksum(raw[4:-4]) != saved_checksum:
        raise ValueError("Invalid CAN fault record")
    sample = dict(zip(CAN_FIELDS, values))
    sample["status_age_ticks"] = [
        (sample["tick"] - sample[f"wheel{i}_status_tick"]) & 0xffffffff
        if sample["valid_mask"] & (1 << (i - 1)) else None
        for i in range(1, 5)
    ]
    return sample


def decode_record(raw):
    magic, sequence, *values, saved_checksum = RECORD.unpack(raw)
    if not magic:
        return None
    if magic != MAGIC or checksum(raw[4:-4]) != saved_checksum:
        raise ValueError("Invalid retained record magic or checksum")
    record = dict(zip(FIELDS, values))
    record["sequence"] = sequence
    record["heartbeat_age_ticks"] = {
        name: (record["tick"] - record[f"{name}_tick"]) & 0xffffffff
        if record["seen_mask"] & (1 << i) else None
        for i, name in enumerate(("app", "rx", "key"))
    }
    return record


def decode(raw):
    if len(raw) != EVIDENCE_SIZE:
        raise ValueError("Unexpected WatchdogResetEvidence size")
    flags, = struct.unpack_from("<I", raw)
    return {
        "reset_flags": f"0x{flags:08X}",
        "iwdg": bool(flags & 0x20000000),
        "before_reset": decode_record(raw[4:4 + RECORD.size]),
        "first_iwdg": decode_record(raw[4 + RECORD.size:]),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    folder = Path(__file__).resolve().parent
    repo = next(p for p in folder.parents if (p / ".git").exists())
    sys.path[:0] = [str(repo / "工创赛/tmp/turn_probe_deps"), str(repo / "工创赛/scripts")]
    from elftools.elf.elffile import ELFFile
    from pyocd.core.helpers import ConnectHelper
    from pyocd.core.session import Session
    from pyocd.core.target import Target
    from pyocd.target.pack.pack_target import PackTargets
    from capture_zone2_pose_trace import verify_flash
    from source_stage2_readonly_sync_probe_20261105 import synchronous_interface

    axf = folder / "3.stm32f407工程/Objects/Vehicle_Integrated/Vehicle_Integrated.axf"
    with axf.open("rb") as stream:
        elf = ELFFile(stream)
        table = elf.get_section_by_name(".symtab")
        symbol, = table.get_symbol_by_name("g_watchdog_reset_evidence")
        can_symbol, = table.get_symbol_by_name("g_watchdog_can_fault")
        can_address, can_size = can_symbol["st_value"], can_symbol["st_size"]
        if can_size != CAN_RECORD.size:
            raise ValueError(f"Unexpected CAN fault symbol size {can_size}")
        address, size = symbol["st_value"], symbol["st_size"]
        if size != EVIDENCE_SIZE:
            raise ValueError(f"Unexpected diagnostic symbol size {size}")
        segments = [(segment["p_paddr"], segment.data()) for segment in elf.iter_segments()
                    if segment["p_type"] == "PT_LOAD" and segment["p_filesz"]]
    if not segments or any(not 0x08000000 <= start <= 0x08080000 - len(data)
                           for start, data in segments):
        raise ValueError("Invalid internal Flash load segments")
    PackTargets.populate_targets_from_pack("D:/keil/Arm/Packs/Keil/STM32F4xx_DFP/1.0.8")
    probe, = [p for p in ConnectHelper.get_all_connected_probes(blocking=False)
              if p.unique_id.casefold() == args.probe.casefold()]
    if not getattr(probe._link._interface, "is_bulk", False):
        raise ValueError("Expected a CMSIS-DAPv2 bulk probe")
    synchronous_interface(probe._link._interface)
    with Session(probe, options={
        "target_override": "stm32f407ve", "connect_mode": "attach", "frequency": 500000,
        "auto_unlock": False, "resume_on_disconnect": False, "no_config": True,
        "dap_protocol": "swd", "cmsis_dap.prefer_v1": False, "cmsis_dap.limit_packets": True,
    }) as session:
        target = session.target
        if target.get_state() != Target.State.RUNNING:
            raise ValueError("Target is not running")
        verified = verify_flash(target, segments)
        first = bytes(target.read_memory_block8(address, size))
        second = bytes(target.read_memory_block8(address, size))
        can_first = bytes(target.read_memory_block8(can_address, can_size))
        can_second = bytes(target.read_memory_block8(can_address, can_size))
        if first != second or can_first != can_second or target.get_state() != Target.State.RUNNING:
            raise ValueError("Readback changed or target stopped")
    args.out.mkdir()
    (args.out / "watchdog-reset.bin").write_bytes(first)
    (args.out / "can-fault.bin").write_bytes(can_first)
    result = dict(decode(first), can_data_fault=decode_can_fault(can_first),
                  flash_bytes_verified=verified, matching_double_read=True)
    output = json.dumps(result, indent=2) + "\n"
    (args.out / "watchdog-reset.json").write_text(output, encoding="utf-8")
    print(output, end="")


if __name__ == "__main__":
    main()
