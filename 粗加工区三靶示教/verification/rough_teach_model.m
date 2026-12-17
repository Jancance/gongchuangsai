% MATLAB-first state-machine precheck for the isolated three-target teach flow.
% Synthetic control-state model only; it does not model motor dynamics or safety IO.
cases = {'normal','replay','bad_frame','timeout','half_disable', ...
    'unstable','drift','interrupt','restore_failure'};
for k = 1:numel(cases)
    assert(run_case(cases{k}), ['failed scenario: ' cases{k}]);
end
fprintf('PASS %d MATLAB state-model scenarios: %s\n', numel(cases), strjoin(cases, ', '));

function ok = run_case(name)
state = 1; seen = 0; mask = 0; fault = 0; restored = 0;
last_sequence = 0;
% State: support, disable, capture point, verify, hold, restore, fault.
[accepted, last_sequence] = command(1, 10, last_sequence); assert(accepted);
state = 2;
if strcmp(name, 'half_disable'), state = 7; fault = 5; end
if state == 2, state = 3; end
for point = 1:3
    if state ~= 3, break; end
    if strcmp(name, 'interrupt') && point == 2, state = 7; fault = 11; break; end
    if strcmp(name, 'bad_frame') && point == 2, state = 7; fault = 6; break; end
    if strcmp(name, 'timeout') && point == 2, state = 7; fault = 6; break; end
    if strcmp(name, 'unstable') && point == 2, state = 7; fault = 8; break; end
    if strcmp(name, 'drift') && point == 2, state = 7; fault = 9; break; end
    [accepted, last_sequence] = command(2, 10 + point, last_sequence);
    if ~accepted, state = 7; fault = 12; break; end
    if strcmp(name, 'replay') && point == 1
        [accepted, last_sequence] = command(2, 10 + point, last_sequence);
        assert(~accepted);
    end
    seen = seen + 1; mask = bitor(mask, bitshift(1, point-1)); state = 3;
end
if state == 3 && mask == 7
    state = 4; [accepted, last_sequence] = command(3, 14, last_sequence);
    assert(accepted); state = 5;
    if strcmp(name, 'restore_failure')
        state = 7; fault = 14;
    else
        [accepted, last_sequence] = command(4, 15, last_sequence);
        assert(accepted); state = 6; restored = 1;
    end
end
if strcmp(name, 'normal') || strcmp(name, 'replay')
    ok = state == 6 && restored && seen == 3 && mask == 7 && fault == 0;
else
    ok = state == 7 && fault ~= 0 && ~restored;
end
end

function [accepted, last_sequence] = command(value, sequence, last_sequence)
accepted = sequence > last_sequence;
if accepted, last_sequence = sequence; end
if value < 1 || value > 4, accepted = false; end
end
