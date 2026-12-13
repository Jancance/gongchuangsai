"""Read-only live monitor for the isolated rough-station firmware."""
import hashlib
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE.parent / "工创赛" / "tmp" / "turn_probe_deps"))

from elftools.elf.elffile import ELFFile
from pyocd.core.helpers import ConnectHelper
from pyocd.coresight.ap import APv1Address, AccessPort
from pyocd.core.session import Session
from pyocd.probe.debug_probe import DebugProbe

AXF = BASE / "Objects" / "Vehicle_Integrated" / "Vehicle_Integrated.axf"
FIELDS = """
g_boot_app_init_done g_radar_zone_selected g_radar_zone_ready g_safety_ready
g_vm_test_request g_can_test_result g_rough_state g_rough_request g_rough_fault
g_rough_enabled g_rough_mask g_rough_frames g_stage3_run g_stage3_state
g_stage3_item g_stage3_phase g_stage3_fault g_stage3_rx g_stage3_rx_bad
g_stage3_align_done g_stage3_error_norm_um g_stage3_placed_count
g_stage3_recovered_count g_stage3_right_um g_stage3_forward_um g_stage3_yaw_mdeg
g_low_wheel_hold_ready g_it_rejected g_it_cause g_startup_axes_state
g_startup_axes_cause g_lift_ruler_cause g_dm_jog_first_fault g_zone2_phase
g_zone2_fault g_safety_fault g_rtos_fault g_can_ctrl_fault_latched
g_dm_can2_logical_position_deg g_startup_extension_current_deg
g_vehicle_lift_current_deg g_stage3_actual_yaw g_stage3_actual_x
g_stage3_actual_depth
g_rough_z_pick_estimate_ms g_rough_z_pick_arrival_ms
g_rough_z_place_estimate_ms g_rough_z_place_arrival_ms
""".split()
SIGNED = {"g_stage3_right_um", "g_stage3_forward_um", "g_stage3_yaw_mdeg"}
FLOATS = {
    "g_dm_can2_logical_position_deg", "g_startup_extension_current_deg",
    "g_vehicle_lift_current_deg", "g_stage3_actual_yaw", "g_stage3_actual_x",
    "g_stage3_actual_depth",
}


def load_image():
    with AXF.open("rb") as stream:
        elf = ELFFile(stream)
        symbols = {
            symbol.name: int(symbol["st_value"])
            for symbol in elf.get_section_by_name(".symtab").iter_symbols()
            if symbol["st_size"]
        }
        sizes = {
            symbol.name: int(symbol["st_size"])
            for symbol in elf.get_section_by_name(".symtab").iter_symbols()
            if symbol["st_size"]
        }
        segments = [
            segment for segment in elf.iter_segments()
            if segment["p_type"] == "PT_LOAD"
            and 0x08000000 <= segment["p_paddr"] < 0x08100000
            and segment["p_filesz"]
        ]
        if len(segments) != 1 or segments[0]["p_paddr"] != 0x08000000:
            raise RuntimeError("Unexpected firmware image layout")
        image = segments[0].data()
    required = FIELDS + ["g_rough_live", "g_rough_time"]
    missing = [name for name in required if name not in symbols]
    if missing:
        raise RuntimeError("Missing symbols " + ", ".join(missing))
    return image, symbols, sizes


def main():
    image, symbols, sizes = load_image()
    digest = hashlib.sha256(image).hexdigest()
    options = {
        "cmsis_dap.libusb_backend": "libusb_package",
        "cmsis_dap.prefer_v1": True,
        "no_config": True,
    }
    session = ConnectHelper.session_with_chosen_probe(
        blocking=False,
        options=options,
        unique_id="2df771c4",
        target_override="cortex_m",
        connect_mode="attach",
        auto_open=False,
        auto_unlock=False,
        resume_on_disconnect=False,
        no_config=True,
        frequency=1000000,
    )
    if session is None:
        raise RuntimeError("CMSIS-DAP 2df771c4 unavailable")

    previous = None
    last_report = 0.0
    try:
        session.open(init_board=False)
        dp = session.target.dp
        dp.connect(DebugProbe.Protocol.SWD)
        ap = AccessPort.create(dp, APv1Address(0))
        if ap.read32(0xE0042000) & 0xFFF != 0x413:
            raise RuntimeError("Unexpected MCU device ID")
        if ap.read32(0xE000EDF0) & (1 << 17):
            raise RuntimeError("Core is halted")
        for offset in range(0, len(image), 4096):
            expected = image[offset:offset + 4096]
            actual = bytes(ap.read_memory_block8(0x08000000 + offset, len(expected)))
            if actual != expected:
                raise RuntimeError("Board firmware does not match the built 29.5-degree image")
        print(f"MONITOR_READY image_sha256={digest} read_only=true", flush=True)

        while True:
            values = {}
            for name in FIELDS:
                raw = ap.read_memory(symbols[name], sizes[name] * 8)
                data = raw.to_bytes(sizes[name], "little")
                if name in FLOATS:
                    values[name] = struct.unpack("<f", data)[0]
                else:
                    values[name] = int.from_bytes(data, "little", signed=name in SIGNED)

            rough = bytes(ap.read_memory_block8(symbols["g_rough_live"], 24))
            live = struct.unpack("<5fI", rough)
            now = time.monotonic()
            state = tuple(values.items()) + tuple(live)
            active = values["g_stage3_state"] not in (0, 6, 9)
            if state != previous or now - last_report >= 5.0:
                stamp = datetime.now().strftime("%H:%M:%S")
                item = values["g_stage3_item"] + 1 if active else 0
                print(
                    f"{stamp} zone={values['g_zone2_phase']} vm={values['g_vm_test_request']} "
                    f"stage={values['g_stage3_state']} phase={values['g_stage3_phase']} item={item} "
                    f"align={values['g_stage3_align_done']} rough={values['g_rough_state']} "
                    f"faults={values['g_zone2_fault']}/{values['g_stage3_fault']}/{values['g_rough_fault']} "
                    f"placed={values['g_stage3_placed_count']} recovered={values['g_stage3_recovered_count']} "
                    f"vision={values['g_stage3_rx']} bad={values['g_stage3_rx_bad']} "
                    f"residual_um={values['g_stage3_right_um']},{values['g_stage3_forward_um']} "
                    f"yaw_mdeg={values['g_stage3_yaw_mdeg']} "
                    f"z_pick_est_actual_ms={values['g_rough_z_pick_estimate_ms']}/{values['g_rough_z_pick_arrival_ms']} "
                    f"z_place_est_actual_ms={values['g_rough_z_place_estimate_ms']}/{values['g_rough_z_place_arrival_ms']} "
                    f"axis_deg={values['g_dm_can2_logical_position_deg']:.2f},"
                    f"{values['g_startup_extension_current_deg']:.2f},"
                    f"{values['g_vehicle_lift_current_deg']:.2f} "
                    f"teach=({live[0]:.2f},{live[3]:.2f}mm,{live[4]:.0f}p) "
                    f"fault_detail={values['g_safety_fault']}/{values['g_rtos_fault']}/"
                    f"{values['g_can_ctrl_fault_latched']}/{values['g_it_cause']}/"
                    f"{values['g_startup_axes_cause']}/{values['g_lift_ruler_cause']}/"
                    f"{values['g_dm_jog_first_fault']}",
                    flush=True,
                )
                previous = state
                last_report = now

            if values["g_stage3_state"] == 6:
                print("TASK_COMPLETE placements=3; no recovery requested", flush=True)
                return
            if values["g_stage3_state"] == 9 or values["g_rough_state"] == 9:
                print("FAULT_LATCHED Preserve this snapshot; no automatic retry", flush=True)
                return
            time.sleep(0.5)
    finally:
        session.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("MONITOR_STOPPED_BY_OPERATOR", flush=True)
