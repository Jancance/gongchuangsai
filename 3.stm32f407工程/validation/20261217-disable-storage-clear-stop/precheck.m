here=fileparts(mfilename('fullpath'));
root=fullfile(here,'..','..');
p=fileread(fullfile(root,'CHASSIS','USER','app_zone2.c'));
assert(~isempty(strfind(p,'Visual clearance is diagnostic only')));
assert(~isempty(strfind(p,'(void)station_terminal_clear(pose,&endpoint);')));
assert(~isempty(strfind(p,'!CarrierPwm_SetTravel(0U)')));
assert(~isempty(strfind(p,'ZONE2_FAULT_BACKEND')));
fprintf('PASS checks=4 visual-clearance-stop-disabled other-stop-paths-retained\n');
fprintf('Source/text guard only; no dynamic simulation, no hardware or physical acceptance.\n');
