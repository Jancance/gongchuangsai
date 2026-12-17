% Source/text guard 2026-12-17 (5th): remove post-ENABLE 0x35 exact-zero gate only.
% Keep 0x3a enabled/fault checks, 0x36 position-stability confirm (tolerance +
% hold timeout 3.5 s), STOP E2 retry, 11 s overall timeout, position-based failure.
here=fileparts(mfilename('fullpath'));
root=fullfile(here,'..','..');
src=fileread(fullfile(root,'CHASSIS','USER','extension_home_only.inc'));
c=0;
i8=strfind(src,'case 8U:'); i9=strfind(src,'case 9U:');
assert(~isempty(i8));
assert(~isempty(strfind(src,'2026-12-17: post-ENABLE 0x35 exact-zero gate removed'))); c=c+1;
% no 0x35 query inside case 8 block: take substring between case 8U and default
j8=src(i8(1):end); jd=strfind(j8,'default:'); blk=j8(1:jd(1)-1);
assert(isempty(strfind(blk,'eh_query(0x35'))); c=c+1;
assert(~isempty(strfind(blk,'eh_phase=9U;return;'))); c=c+1;
% position stability and 0x3a remain
assert(~isempty(strfind(src,'if(eh_reply.Data[1]&0x0cU){eh_fail(5U);return;}'))); c=c+1;
assert(~isempty(strfind(src,'if(!(eh_reply.Data[1]&1U)){g_extension_hold_samples=0U;return;}'))); c=c+1;
assert(~isempty(strfind(src,'if(!eh_query(0x36,7U) || eh_reply.Data[1]>1U){eh_fail(4U);return;}'))); c=c+1;
assert(~isempty(strfind(src,'if(!(delta<=VEHICLE_EXTENSION_HOLD_POSITION_TOL_DEG)){eh_fail(5U);return;}'))); c=c+1;
assert(~isempty(strfind(src,'if(++g_extension_hold_samples>=VEHICLE_EXTENSION_HOLD_CONFIRM_SAMPLES){'))); c=c+1;
% stop retry / overall timeout / pre-stop flow intact
assert(~isempty(strfind(src,'eh_last_exchange==1U && eh_last_flags==0xE2U && eh_stop_retry<20U'))); c=c+1;
assert(~isempty(strfind(src,'eh_fail(3U);return;'))); c=c+1;
assert(~isempty(strfind(src,'(eh_seen || g_extension_home_done_notice))eh_phase=2U;'))); c=c+1;
assert(~isempty(strfind(src,'(int32_t)(now-eh_hold_begin)') ) || ~isempty(strfind(src,'now-eh_hold_begin>=VEHICLE_EXTENSION_HOLD_TIMEOUT_MS'))); c=c+1;
% untouched pieces
hdr=fileread(fullfile(root,'USER','vehicle_parameters.h'));
assert(~isempty(strfind(hdr,'#define VEHICLE_STATION_PREPARE_DISTANCE_MM 600.0f'))); c=c+1;
assert(~isempty(strfind(hdr,'#define VEHICLE_EXTENSION_HOLD_CONFIRM_SAMPLES 1U'))); c=c+1;
assert(~isempty(strfind(hdr,'#define VEHICLE_EXTENSION_HOLD_POSITION_TOL_DEG 3.0f'))); c=c+1;
fprintf('PASS checks=%d eh_post_enable_zero_gate=removed hold_tol=3.0deg confirm=1 sample timeout=3500ms\n',c);
fprintf('Source/text guard only; no dynamic simulation, no physical acceptance.\n');
