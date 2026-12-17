% Source/text guard for 2026-12-17 edits: skip post-home 0x35 zero wait (STOP directly),
% keep ENABLE-stage hold confirmations; revert middle-ring X to 0.0 while yaw stays 181.7.
here=fileparts(mfilename('fullpath'));
inc=fileread(fullfile(here,'..','..','CHASSIS','USER','extension_home_only.inc'));
hdr=fileread(fullfile(here,'..','..','USER','vehicle_parameters.h'));
c=0;
% home-done path goes straight to position read (no phase1 zero-wait branch)
assert(isempty(strfind(inc,'eh_phase==1U'))); c=c+1;
assert(~isempty(strfind(inc,'(eh_seen || g_extension_home_done_notice))eh_phase=2U;'))); c=c+1;
% no pre-STOP zero-wait phase4; STOP is reached directly
assert(isempty(strfind(inc,'eh_phase=4U;return;'))); c=c+1;
assert(~isempty(strfind(inc,'eh_phase=5U;return;'))); c=c+1;
% protections preserved: 0x3a checks, 0x3b checks, STOP/ENABLE control, hold confirm (0x35+0x36), timeouts
assert(~isempty(strfind(inc,'eh_reply.Data[1]&0x0cU'))); c=c+1;
assert(~isempty(strfind(inc,'eh_control(stop,4U)'))); c=c+1;
assert(~isempty(strfind(inc,'eh_control(enable,5U)'))); c=c+1;
assert(~isempty(strfind(inc,'if(eh_reply.Data[2] || eh_reply.Data[3]){g_extension_hold_samples=0U;eh_phase=7U;return;}'))); c=c+1;
assert(~isempty(strfind(inc,'VEHICLE_EXTENSION_HOLD_TIMEOUT_MS'))); c=c+1;
assert(~isempty(strfind(inc,'11000U:2500U'))); c=c+1;
assert(~isempty(strfind(inc,'0x3b,3U'))); c=c+1;
% parameters: yaw middle 181.7, X middle reverted to 0.0, storage untouched
tok=regexp(hdr,'#define\s+VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG\s*\{([^}]*)\}','tokens','once');
v=str2double(strsplit(strrep(strrep(tok{1},'f',''),'F',''),','));
assert(abs(v(2)-181.7)<1e-6 && abs(v(1)-220.7733948)<1e-6 && abs(v(3)-141.7386353)<1e-6); c=c+1;
tok=regexp(hdr,'#define\s+VEHICLE_STAGE3_STANDALONE_RING_X_MM\s*\{([^}]*)\}','tokens','once');
x=str2double(strsplit(strrep(strrep(tok{1},'f',''),'F',''),','));
assert(abs(x(2))<1e-9 && abs(x(1)-6.7747145)<1e-6 && abs(x(3)-5.1800671)<1e-6); c=c+1;
tok=regexp(hdr,'#define\s+VEHICLE_STAGE3_STORAGE_RING_YAW_DEG\s*\{([^}]*)\}','tokens','once');
s=str2double(strsplit(strrep(strrep(tok{1},'f',''),'F',''),','));
assert(abs(s(2)-180.55)<1e-6); c=c+1;
fprintf('PASS checks=%d yaw=[%.4f %.4f %.4f] x=[%.4f %.4f %.4f]\n',c,v,x);
fprintf('Source/text guard only; no dynamic simulation, no physical acceptance.\n');
