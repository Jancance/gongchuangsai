% Source/text guard 2026-12-17 (3rd): (1) stage3 start request transient reject gets
% bounded 800 ms retry (not instant fault), RegionDispatch tolerates pending start;
% (2) source approach prepare distance 400->600 mm; (3) source approaching skips the
% startup-reference gate so the early arm-out (IT3 180/65) is dispatched.
here=fileparts(mfilename('fullpath'));
root=fullfile(here,'..','..');
s3=fileread(fullfile(root,'CHASSIS','USER','stage3_cycle.inc'));
rd=fileread(fullfile(root,'CHASSIS','USER','region_dispatch.inc'));
hdr=fileread(fullfile(root,'USER','vehicle_parameters.h'));
c=0;
% stage3 retry logic
assert(~isempty(strfind(s3,'#define S3_START_RETRY_MS 800U'))); c=c+1;
assert(~isempty(strfind(s3,'static uint32_t s3_start_retry,s3_start_retry_tick;'))); c=c+1;
assert(~isempty(strfind(s3,'uint32_t Stage3_StartPending(void){return s3_start_retry;}'))); c=c+1;
assert(~isempty(strfind(s3,'if(request==9U)s3_start_retry=0U;'))); c=c+1;
assert(~isempty(strfind(s3,'if((int32_t)(now-s3_start_retry_tick)>=S3_START_RETRY_MS){s3_start_retry=0U;g_stage3_rejected++;request=0U;}'))); c=c+1;
assert(~isempty(strfind(s3,'if(!s3_start_retry){s3_start_retry=1U;s3_start_retry_tick=now;return;}'))); c=c+1;
assert(~isempty(strfind(s3,'if(request==1U){if(!s3_start_retry){s3_start_retry=1U;s3_start_retry_tick=now;return;}return;}'))); c=c+1;
assert(~isempty(strfind(s3,'if(request==1U)s3_start_retry=0U;'))); c=c+1;
% original success path preserved
assert(~isempty(strfind(s3,'if(++g_stage3_run==0U)g_stage3_run=1U;'))); c=c+1;
assert(~isempty(strfind(s3,'if(request==1U)S3_ReplayBegin();'))); c=c+1;
% region dispatch: fault tolerant + gate relaxation for source approach
assert(~isempty(strfind(rd,'(g_stage3_run!=rm_task.run_id && !Stage3_StartPending()))'))); c=c+1;
assert(~isempty(strfind(rd,'!(station.kind==APP_ZONE2_SOURCE && AppZone2_StationApproaching())'))); c=c+1;
assert(~isempty(strfind(rd,'if(g_chassis_auto_active || AppZone2_StationApproaching())return;'))); c=c+1;
% early arm deploy chain unchanged
assert(~isempty(strfind(rd,'g_it_dm_deg=180.0f;g_it_extension_mm=65.0f;'))); c=c+1;
assert(~isempty(strfind(rd,'g_it_request=3U;rm_preturn=1U;'))); c=c+1;
% param 600 mm and source-stream XY alignment kept (previous state)
tok=regexp(hdr,'#define\s+VEHICLE_STATION_PREPARE_DISTANCE_MM\s+([0-9.]+)f','tokens','once');
assert(abs(str2double(tok{1})-600.0)<1e-6); c=c+1;
src=fileread(fullfile(root,'CHASSIS','USER','source_mcu_cycle.inc'));
assert(~isempty(strfind(src,'if(SourceBodyStep_StreamXY(g_source_cycle_run,g_source_cycle_pose,sc_frame,'))); c=c+1;
tok=regexp(hdr,'#define\s+VEHICLE_STAGE3_STANDALONE_RING_X_MM\s*\{([^}]*)\}','tokens','once');
x=str2double(strsplit(strrep(strrep(tok{1},'f',''),'F',''),','));
assert(abs(x(2)*315.5-215.5)<1e-3); c=c+1;
tok=regexp(hdr,'#define\s+VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG\s*\{([^}]*)\}','tokens','once');
v=str2double(strsplit(strrep(strrep(tok{1},'f',''),'F',''),','));
assert(abs(v(2)-181.7)<1e-6); c=c+1;
fprintf('PASS checks=%d prepare=%.0fmm retry_ms=800 mid_x_pulses=%.3f yaw=%.2f\n',c,str2double(tok{1}),x(2)*315.5,v(2));
fprintf('Source/text guard only; no dynamic simulation, no physical acceptance.\n');
