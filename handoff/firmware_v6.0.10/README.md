# V6.0.10 local release

V6.0.10 restores the V5.14.23 station-correction scale and the source-zone +5 mm X target bias. The Orange Pi candidate uses the existing stable five-frame rim fit on the deployed 1280×960 entry while retaining the 5 px RMS acceptance gate.

## Artifacts

- `Vehicle_Integrated-v6.0.10.bin` is the match-build integrated STM32 image. Its SHA-256 is recorded in `v6.0.10-delivery.json`.
- `Vehicle_Offline-v6.0.10.bin` is the offline target image.
- `pi/` contains the deployed 1280×960 Pi sources, deployment verifier and hash record. `pi/previous/v6.0.9/` preserves the replaced Pi 1280 adapter for rollback.
- `preflight/` contains the two Keil build logs, MATLAB model, model log and Python regression output.
- `field/` contains the 2026-12-10 read-only monitor summary. The full memory trace is retained in the local workspace and excluded from this publication.

## Validation status

Both Keil targets built with zero errors and warnings. The BIN images extracted from their AXFs match the published BIN files. MATLAB R2020a passed 2,304 heading/vector envelope cases. Seven Pi/full-map tests passed. The Pi patch is deployed, its service remained active with zero systemd restarts and three consecutive capture-growth checks passed.

STM32 V6.0.10 was verified against the full flash image. A single user-controlled PC13 start ended in an MCU reset after 1.680 seconds with zero completed legs. The first captured flags were `g_startup_axes_cause=7` and `g_dm_jog_first_fault=14`. Source review shows cause 7 propagates the DM jog fault. Reason 14 can arise from more than one angle/direction validation branch, and the trace lacks data to distinguish them. No automatic retry occurred. Treat field acceptance and the exact reset cause as unresolved.

The radar issue also remains open. The monitor contains grid IDs but no raw point-cloud data, so it cannot distinguish grid-2 classification from a missing paired GRID event. No point-cloud diagnostic firmware is included.
