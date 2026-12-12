from pathlib import Path


root = Path(__file__).resolve().parent
user = root / "3.stm32f407工程" / "CHASSIS" / "USER"
low = (user / "pzq_commit_overlap.inc").read_text(encoding="latin1")
parallel = (user / "vehicle_source_parallel.inc").read_text(encoding="latin1")


def section(source: str, start: str, end: str, offset: int = 0) -> str:
    first = source.index(start, offset)
    last = source.index(end, first)
    return source[first:last]


low_service_start = low.index("static void Low_Service(uint32_t now)")
pickup_phase = section(low, " case 4U:", " case 5U:", low_service_start)
assert "if(!Low_PickReadyForReturn(now))return;" in pickup_phase
assert "if(!Low_Group(5U,g_low_lift_retract_axes" in pickup_phase
assert pickup_phase.index("if(!Low_PickReadyForReturn(now))return;") < pickup_phase.index("if(!Low_Group(5U,g_low_lift_retract_axes")

pick_ready = section(
    low,
    "static uint32_t Low_PickReadyForReturn(uint32_t now)",
    "#endif",
)
assert "VEHICLE_PICKUP_CLAMP_TO_LIFT_MS" in pick_ready
assert "vsp_group.done=g_source_parallel_done_mask=axes;" in pick_ready
assert "VSP_ReleaseStoppedGroup();" in pick_ready

low_group = section(
    low,
    "static uint32_t Low_Group(uint32_t phase,uint32_t axes,float yaw,float extension,float depth)",
    "static void Low_PublishLift",
)
assert "command.kind=phase==2U || phase==4U?SPF_CMD_PICK:SPF_CMD_TRANSFER;" in low_group
assert "if(phase==5U){vsp_group.delayed_mask=SPF_DM;vsp_group.release_mask=axes&~SPF_DM;}" in low_group

begin_transfer = section(
    parallel,
    "uint32_t VehicleArm_BeginSourceParallel(const SPF_Command *command",
    "uint32_t VehicleArm_SourceParallelCanAllowed",
)
assert "const uint32_t handoff=0U;" in begin_transfer
assert "(!handoff && (VehicleArm_Busy() || vsp_owned))" in begin_transfer
assert "else if(!SPF_GroupBegin(&vsp_group,command,&io,sweep_verified,90,VEHICLE_AXIS_TIMEOUT_MS))return 0;" in begin_transfer
assert "vsp_return_pending=handoff;" in begin_transfer
assert "Low_ReturnService" not in low
assert "if(g_low_phase==5U && vsp_return_pending)" not in low

result = """PASS pickup completion and clamp gate precede the ordinary phase-5 transfer
PASS phase-5 motion is SPF_CMD_TRANSFER and uses the existing group owner
PASS cached-return retry and post-pick one-off broadcast path are absent
"""
(root / "return_test.log").write_text(result, encoding="utf-8", newline="\n")
print(result, end="")
