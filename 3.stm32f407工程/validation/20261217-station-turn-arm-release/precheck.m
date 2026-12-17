% Source/text guard 2026-12-17 (4th): stations whose terminal section is an in-place
% radar turn hold the early arm pre-turn until the turn is nearly done (last 600 ms);
% stations without such a turn keep the early prepare-distance dispatch; the startup
% reference flag clears during approach once references are already satisfied.
here=fileparts(mfilename('fullpath'));
root=fullfile(here,'..','..');
az=fileread(fullfile(root,'CHASSIS','USER','app_zone2.c'));
ah=fileread(fullfile(root,'CHASSIS','USER','app_zone2.h'));
rd=fileread(fullfile(root,'CHASSIS','USER','region_dispatch.inc'));
va=fileread(fullfile(root,'CHASSIS','USER','vehicle_arm.c'));
vh=fileread(fullfile(root,'CHASSIS','USER','vehicle_arm.h'));
c=0;
assert(~isempty(strfind(az,'#define STATION_TURN_ARM_LEAD_MS 600U'))); c=c+1;
assert(~isempty(strfind(az,'volatile uint32_t g_zone2_station_turn_remaining_ms=0xffffffffU;'))); c=c+1;
assert(~isempty(strfind(az,'uint32_t AppZone2_StationTurnHold(void)'))); c=c+1;
assert(~isempty(strfind(az,'if(g_zone2_phase!=ZONE2_TRACK || !s_station_incoming || !s_trajectory.section_count)return 0U;'))); c=c+1;
assert(~isempty(strfind(az,'if(!stationary_radar_turn(s_trajectory.section_count-1U))return 0U;'))); c=c+1;
assert(~isempty(strfind(az,'g_zone2_station_turn_remaining_ms<=STATION_TURN_ARM_LEAD_MS);'))); c=c+1;
assert(~isempty(strfind(az,'g_zone2_station_turn_remaining_ms=turn_elapsed<(int32_t)end?'))); c=c+1;
assert(~isempty(strfind(az,'} else g_zone2_station_turn_remaining_ms=0xffffffffU;'))); c=c+1;
assert(~isempty(strfind(ah,'uint32_t AppZone2_StationTurnHold(void);'))); c=c+1;
assert(~isempty(strfind(rd,'if(AppZone2_StationTurnHold())return;'))); c=c+1;
assert(~isempty(strfind(rd,'if(VehicleArm_ReferencesReady() && it_at_top())g_region_startup_reference_state=2U;'))); c=c+1;
assert(~isempty(strfind(rd,'else if(station.kind!=APP_ZONE2_SOURCE)return;'))); c=c+1;
assert(~isempty(strfind(rd,'if(ready==2U)(void)AppZone2_StationComplete(station.ticket,0U);'))); c=c+1;
assert(~isempty(strfind(va,'uint32_t VehicleArm_ReferencesReady(void){return SingleTeach_ReferencesReady();}'))); c=c+1;
assert(~isempty(strfind(vh,'uint32_t VehicleArm_ReferencesReady(void);'))); c=c+1;
% earlier behaviours preserved
hdr=fileread(fullfile(root,'USER','vehicle_parameters.h'));
add=fileread(fullfile(root,'CHASSIS','USER','source_mcu_cycle.inc'));
s3=fileread(fullfile(root,'CHASSIS','USER','stage3_cycle.inc'));
assert(~isempty(strfind(hdr,'#define VEHICLE_STATION_PREPARE_DISTANCE_MM 600.0f'))); c=c+1;
assert(~isempty(strfind(add,'if(SourceBodyStep_StreamXY(g_source_cycle_run,g_source_cycle_pose,sc_frame,'))); c=c+1;
assert(~isempty(strfind(s3,'#define S3_START_RETRY_MS 800U'))); c=c+1;
fprintf('PASS checks=%d station_turn_arm_lead_ms=600 prepare=600\n',c);
fprintf('Source/text guard only; no dynamic simulation, no physical acceptance.\n');
