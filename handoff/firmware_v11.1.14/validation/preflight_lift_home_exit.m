% V11.1.14 lift ruler initial-homing phase 28 check (state logic only).
% Purpose: verify that the initial homing can proceed to the existing fresh
% zero-speed / position / encoder checks when 0x3A in-position is not yet set,
% while all real fault and non-initial paths remain unchanged.
clear;

n_checks = 0;

%% 1. Pure decision table: old vs new phase 28 status condition.
for op = [0 1 2]
    for f = 0:255
        old_ok = (bitand(f,2) ~= 0) && (bitand(f,12) == 0);
        new_ok = phase28_new(op,f);
        if op == 0
            assert(new_ok == ((bitand(f,12) == 0) && ...
                ((bitand(f,1) ~= 0) || (bitand(f,2) ~= 0))));
            assert(new_ok || ~old_ok);       % only relaxes the initial path
        else
            assert(new_ok == old_ok);        % all other operations unchanged
        end
        n_checks = n_checks + 1;
    end
end

% The observed failure: enabled, not in-position, no stall/protection.
assert(phase28_old(0,hex2dec('01')) == false);
assert(phase28_new(0,hex2dec('01')) == true);
% Idle/disabled and not in-position is still rejected.
assert(phase28_new(0,hex2dec('00')) == false);
% A normal post-home state (either in-position only or enabled+in-position).
assert(phase28_new(0,hex2dec('02')) == true);
assert(phase28_new(0,hex2dec('03')) == true);
% Stall / stall-protection are still hard failures.
assert(phase28_new(0,hex2dec('05')) == false);
assert(phase28_new(0,hex2dec('09')) == false);
assert(phase28_new(0,hex2dec('0D')) == false);
% Non-initial homing (operation != 0) keeps the original in-position rule.
assert(phase28_new(2,hex2dec('01')) == false);
assert(phase28_new(2,hex2dec('02')) == true);
assert(phase28_new(1,hex2dec('01')) == false);
n_checks = n_checks + 11;

% 0x3B home-status predicates used by phases 24/27 remain unchanged.
assert(home_status_ok(hex2dec('03')) == true);
assert(home_status_ok(hex2dec('07')) == true);   % still running: wait
assert(home_status_ok(hex2dec('0B')) == false);  % home failed bit
assert(home_status_ok(hex2dec('02')) == false);
assert(home_status_ok(hex2dec('01')) == false);
n_checks = n_checks + 5;

%% 2. Downstream model: phase 28 -> phase 29 zero speed -> phase 30 position.
% Current run: op=0, flags=0x01, fresh speed zero, position unchanged.
[r_old,~] = homing_exit_model(false,0,[1 1 1],[0 0 0],-67,-67,100);
[r_new,~] = homing_exit_model(true,0,[1 1 1],[0 0 0],-67,-67,100);
assert(strcmp(r_old,'driver_fault'));
assert(strcmp(r_new,'accepted'));
n_checks = n_checks + 2;

% Speed 3.9 RPM persists for two samples, then zero for three samples:
% the initial position is not accepted until the fresh zeros run out.
flags = [1 1 1 1 1];
speeds = [39 39 0 0 0];
[r,iterations] = homing_exit_model(true,0,flags,speeds,-67,-67,100);
assert(strcmp(r,'accepted'));
assert(iterations == 5);
n_checks = n_checks + 2;

% Nonzero speed with no fresh zero must never accept and must keep checking
% 0x3A on every loop (an invalid status appearing later still fails).
flags = [1 1 0 1];
speeds = [39 39 39 39];
[r,iterations] = homing_exit_model(true,0,flags,speeds,-67,-67,100);
assert(strcmp(r,'driver_fault'));
assert(iterations == 3);
n_checks = n_checks + 2;

% Fresh position outside the existing 0.2mm-equivalent exit tolerance fails.
limit = floor(80*360*100/3200); % scale=100, SOURCE_HOME_EXIT_TOLERANCE_PULSES=80
assert(abs((-67+limit+1)-(-67)) > limit);
[r,~] = homing_exit_model(true,0,[1 1 1],[0 0 0],-67+limit+1,-67,100);
assert(strcmp(r,'position_fault'));
[r,~] = homing_exit_model(true,0,[1 1 1],[0 0 0],-67+limit,-67,100);
assert(strcmp(r,'accepted'));
n_checks = n_checks + 3;

% Protection appearing during the zero-speed wait fails immediately.
flags = [1 1 4];
speeds = [39 39 39];
[r,iterations] = homing_exit_model(true,0,flags,speeds,-67,-67,100);
assert(strcmp(r,'driver_fault'));
assert(iterations == 3);
n_checks = n_checks + 2;

% Non-initial operation remains strict even with otherwise good timing.
[r,~] = homing_exit_model(true,2,[1 1 1],[0 0 0],-67,-67,100);
assert(strcmp(r,'driver_fault'));
n_checks = n_checks + 1;

fprintf('PASS: lift initial-homing phase 28 checks (%d checks).\n',n_checks);
fprintf('Current failure (op=0, flags=0x01) is rejected by old logic, accepted by new logic; zero-speed, position, protection and non-initial checks remain.\n');

% ---- Pure predicates matching the C conditions ----
function ok = phase28_old(op, flags)
    % The old code did not gate on operation.
    ok = (bitand(flags,2) ~= 0) && (bitand(flags,12) == 0);
end

function ok = phase28_new(op, flags)
    if op == 0
        ok = (bitand(flags,12) == 0) && (bitand(flags,3) ~= 0);
    else
        ok = (bitand(flags,12) == 0) && (bitand(flags,2) ~= 0);
    end
end

function ok = home_status_ok(flags)
    % Bits 0/1 ready and no 0x38 failure/reserved bits. Bit 2 means still
    % homing and is handled by the existing wait in the C loop.
    ok = (bitand(flags,3) == 3) && (bitand(flags,56) == 0);
end

function [result, iterations] = homing_exit_model(use_new, op, flags_seq, speed_seq, pos, top, scale)
    % Models phase 28 -> phase 29 -> phase 30 only. Existing controller
    % timeout/communication/stop machinery is outside this local model.
    stable = 0;
    result = 'not_settled';
    for iterations = 1:numel(speed_seq)
        if iterations > numel(flags_seq)
            result = 'no_status_data';
            return;
        end
        flags = flags_seq(iterations);
        if use_new
            ok = phase28_new(op, flags);
        else
            ok = phase28_old(op, flags);
        end
        if ~ok
            result = 'driver_fault';
            return;
        end
        if speed_seq(iterations) ~= 0
            stable = 0;
        else
            stable = stable + 1;
        end
        if stable < 3
            continue; % C returns to phase 28 here.
        end
        limit = floor(80*360*scale/3200);
        if abs(pos - top) > limit
            result = 'position_fault';
        else
            result = 'accepted';
        end
        return;
    end
end
