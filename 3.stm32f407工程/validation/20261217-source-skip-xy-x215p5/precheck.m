% Source/text guard for 2026-12-17 (3B): source arrival skips chassis XY correction
% (no SourceBodyStep_StreamXY in source_mcu_cycle.inc), keeps fresh stopped frame ->
% Stream(7) -> state 5 wheel hold -> pick; early arm deploy (RM_Start IT3 180/65) kept;
% rough middle-ring X target 0.6830428 mm = 215.5 pulses, yaw 181.7 unchanged.
here=fileparts(mfilename('fullpath'));
root=fullfile(here,'..','..');
src=fileread(fullfile(root,'CHASSIS','USER','source_mcu_cycle.inc'));
rd=fileread(fullfile(root,'CHASSIS','USER','region_dispatch.inc'));
hdr=fileread(fullfile(root,'USER','vehicle_parameters.h'));
c=0;
% 1) XY correction removed from bound source path
assert(isempty(strfind(src,'SourceBodyStep_StreamXY'))); c=c+1;
assert(isempty(strfind(src,'sc_pixel_milli<=Pixel_XYTolerance(1U,0U)'))); c=c+1;
% 2) path now: fresh observation + heading -> Stream(7) -> state 5
assert(~isempty(strfind(src,'if(V9_HwtReady()){'))); c=c+1;
assert(~isempty(strfind(src,'if(!SC_ObservationValid(now) || (v9_observation.legacy && now-sc_rx_tick+sc_frame_age>200U))return;'))); c=c+1;
assert(~isempty(strfind(src,'observed_ms,7U,0U,0.0f)!=2U)return;'))); c=c+1;
assert(~isempty(strfind(src,'Pixel_Record(g_source_cycle_run,PX_LOCK,now);'))); c=c+1;
assert(~isempty(strfind(src,'g_source_cycle_state=5U;'))); c=c+1;
assert(~isempty(strfind(src,'goto wheel_hold;'))); c=c+1;
% 3) protections kept: timeout release, yaw ready, state 5/6 unchanged
assert(~isempty(strfind(src,'if(Pixel_TimeoutRelease(g_source_cycle_run)){'))); c=c+1;
assert(~isempty(strfind(src,'if(!g_low_wheel_hold_ready){'))); c=c+1;
% 4) early arm deploy kept (RM_Start 180deg + 65mm, approach prepare)
assert(~isempty(strfind(rd,'g_it_dm_deg=180.0f;g_it_extension_mm=65.0f;'))); c=c+1;
assert(~isempty(strfind(rd,'g_it_request=3U;rm_preturn=1U;'))); c=c+1;
% 5) parameters: yaw middle 181.7; X middle 215.5 pulses; others unchanged; storage untouched
tok=regexp(hdr,'#define\s+VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG\s*\{([^}]*)\}','tokens','once');
v=str2double(strsplit(strrep(strrep(tok{1},'f',''),'F',''),','));
assert(abs(v(2)-181.7)<1e-6 && abs(v(1)-220.7733948)<1e-6 && abs(v(3)-141.7386353)<1e-6); c=c+1;
tok=regexp(hdr,'#define\s+VEHICLE_STAGE3_STANDALONE_RING_X_MM\s*\{([^}]*)\}','tokens','once');
x=str2double(strsplit(strrep(strrep(tok{1},'f',''),'F',''),','));
assert(abs(x(1)-6.7747145)<1e-6 && abs(x(3)-5.1800671)<1e-6); c=c+1;
pulses=x(2)*315.5;
assert(abs(pulses-215.5)<1e-3); c=c+1;
assert(abs(x(2)-0.6830428)<1e-7); c=c+1;
tok=regexp(hdr,'#define\s+VEHICLE_STAGE3_STORAGE_RING_YAW_DEG\s*\{([^}]*)\}','tokens','once');
s=str2double(strsplit(strrep(strrep(tok{1},'f',''),'F',''),','));
assert(abs(s(2)-180.55)<1e-6); c=c+1;
fprintf('PASS checks=%d yaw=[%.4f %.4f %.4f] x=[%.4f %.7f %.4f] mid_pulses=%.3f mid_deg4310=%.4f\n',c,v,x,pulses,pulses*360/3200);
fprintf('Source/text guard only; no dynamic simulation, no physical acceptance.\n');
