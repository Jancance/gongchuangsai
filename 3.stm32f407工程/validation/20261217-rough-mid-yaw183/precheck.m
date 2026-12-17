% Precheck: rough-area (standalone) middle-ring placement yaw 180.0 -> 183.0 (+3 deg).
% Parses the real macro values from USER/vehicle_parameters.h; no dynamics model.
here = fileparts(mfilename('fullpath'));
hdr = fullfile(here, '..', '..', 'USER', 'vehicle_parameters.h');
txt = fileread(hdr);
checks = 0;

tok = regexp(txt, '#define\s+VEHICLE_STAGE3_STANDALONE_RING_YAW_DEG\s*\{([^}]*)\}', 'tokens', 'once');
assert(~isempty(tok), 'STANDALONE_RING_YAW_DEG not found'); checks = checks + 1;
vals = str2double(strsplit(strrep(strrep(tok{1}, 'f', ''), 'F', ''), ','));
assert(numel(vals) == 3); checks = checks + 1;

% 1) exact edited values (only middle changed)
assert(abs(vals(1) - 220.7733948) < 1e-6); checks = checks + 1;
assert(abs(vals(2) - 183.0) < 1e-6);       checks = checks + 1;
assert(abs(vals(3) - 141.7386353) < 1e-6); checks = checks + 1;

% 2) delta vs previous baseline 180.0 and admission range used by S3_Config (0..270)
assert(abs((vals(2) - 180.0) - 3.0) < 1e-6); checks = checks + 1;
assert(all(vals >= 0 & vals <= 270));        checks = checks + 1;
assert(vals(2) >= 0 && vals(2) <= 270);      checks = checks + 1;

% 3) storage ring table must stay untouched
tok2 = regexp(txt, '#define\s+VEHICLE_STAGE3_STORAGE_RING_YAW_DEG\s*\{([^}]*)\}', 'tokens', 'once');
assert(~isempty(tok2)); checks = checks + 1;
sv = str2double(strsplit(strrep(strrep(tok2{1}, 'f', ''), 'F', ''), ','));
assert(numel(sv) == 3); checks = checks + 1;
assert(abs(sv(1) - 221.3233948) < 1e-6 && abs(sv(2) - 180.55) < 1e-6 && abs(sv(3) - 142.2886353) < 1e-6);
checks = checks + 1;

% 4) values stay distinct after the +3 deg change (mid vs left/right)
assert(abs(vals(2) - vals(1)) > 1.0 && abs(vals(2) - vals(3)) > 1.0); checks = checks + 1;

fprintf('PASS checks=%d rough_ring_yaw=[%.7f %.7f %.7f] mid_delta=%.1f storage_yaw=[%.3f %.2f %.3f]\n', ...
    checks, vals(1), vals(2), vals(3), vals(2) - 180.0, sv(1), sv(2), sv(3));
fprintf('Model only; macro text check, no physical acceptance.\n');
