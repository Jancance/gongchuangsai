% Source/text guard 2026-12-17 (clarified 3B): keep vision-driven chassis XY correction
% at source arrival (StreamXY restored, original tolerance condition), keep arm deployed
% early on approach (RM_Start 180deg+65mm at 400mm prepare), keep rough middle-ring
% X target 215.5 pulses (0.6830428 mm) and yaw 181.7.
here=fileparts(mfilename('fullpath'));
root=fullfile(here,'..','..');
src=fileread(fullfile(root,'CHASSIS','USER','source_mcu_cycle.inc'));
rd=fileread(fullfile(root,'CHASSIS','USER','region_dispatch.inc'));
az=fileread(fullfile(root,'CHASSIS','USER','app_zone2.c'));
hdr=fileread(fullfile(root,'USER','vehicle_parameters.h'));
c=0;
assert(~isempty(strfind(src,'if(SourceBodyStep_StreamXY(g_source_cycle_run,g_source_cycle_pose,sc_frame,'))); c=c+1;
assert(~isempty(strfind(src,'sc_rx_tick-sc_frame_age,(float)right/1000.0f,(float)forward/1000.0f)){'))); c=c+1;
assert(~isempty(strfind(src,'if((v9_observation.legacy ? g_source_cycle_error_milli_mm<=10000U :'))); c=c+1;
assert(~isempty(strfind(src,'sc_pixel_milli<=Pixel_XYTolerance(1U,0U)) && V9_HwtReady()){'))); c=c+1;
assert(~isempty(strfind(src,'if(Pixel_TimeoutRelease(g_source_cycle_run)){'))); c=c+1;
assert(~isempty(strfind(src,'observed_ms,7U,0U,0.0f)!=2U)return;'))); c=c+1;
assert(~isempty(strfind(src,'g_source_cycle_state=5U;'))); c=c+1;
% early arm deploy preserved
assert(~isempty(strfind(rd,'g_it_axes=SPF_DM|SPF_EXT;'))); c=c+1;
assert(~isempty(strfind(rd,'g_it_dm_deg=180.0f;g_it_extension_mm=65.0f;'))); c=c+1;
assert(~isempty(strfind(rd,'g_it_request=3U;rm_preturn=1U;g_region_x_prepare_ms=g_region_approach_turn_ms=now;'))); c=c+1;
assert(~isempty(strfind(az,'remaining>VEHICLE_STATION_PREPARE_DISTANCE_MM'))); c=c+1;
assert(~isempty(strfind(rd,'(!g_chassis_auto_active'))); c=c+1;
assert(~isempty(strfind(rd,'AppZone2_StationApproaching() && it_at_top() &&'))); c=c+1;
% params
tok=regexp(hdr,'#define\s+VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG\s*\{([^}]*)\}','tokens','once');
v=str2double(strsplit(strrep(strrep(tok{1},'f',''),'F',''),','));
assert(abs(v(2)-181.7)<1e-6 && abs(v(1)-220.7733948)<1e-6 && abs(v(3)-141.7386353)<1e-6); c=c+1;
tok=regexp(hdr,'#define\s+VEHICLE_STAGE3_STANDALONE_RING_X_MM\s*\{([^}]*)\}','tokens','once');
x=str2double(strsplit(strrep(strrep(tok{1},'f',''),'F',''),','));
pulses=x(2)*315.5;
assert(abs(x(1)-6.7747145)<1e-6 && abs(x(3)-5.1800671)<1e-6 && abs(x(2)-0.6830428)<1e-7 && abs(pulses-215.5)<1e-3); c=c+1;
tok=regexp(hdr,'#define\s+VEHICLE_STAGE3_STORAGE_RING_YAW_DEG\s*\{([^}]*)\}','tokens','once');
s=str2double(strsplit(strrep(strrep(tok{1},'f',''),'F',''),','));
assert(abs(s(2)-180.55)<1e-6); c=c+1;
fprintf('PASS checks=%d yaw=[%.4f %.4f %.4f] x=[%.4f %.7f %.4f] mid_pulses=%.3f mid_deg4310=%.4f\n',c,v,x,pulses,pulses*360/3200);
fprintf('Source/text guard only; no dynamic simulation, no physical acceptance.\n');
