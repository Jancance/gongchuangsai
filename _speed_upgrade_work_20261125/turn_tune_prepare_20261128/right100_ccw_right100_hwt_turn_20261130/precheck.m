% Verify raw HWT target anchoring, angle wrap and stale-map isolation.
wrap = @(x) mod(x+180,360)-180;
rpm = @(e) (e>.5).*max(0,min(210,floor(2.5*e/(6*77/418)+.5)));
checks = 0;
for map0 = [-179.9 -90 0 90 179.9]
    for raw0 = [-179.9 -120 -45 0 45 120 179.9]
        rawTarget = wrap(raw0+90);
        mapTarget = wrap(map0+90);
        for traveled = [0 5 10 45 74 75 80 89 89.5 90 91]
            current = wrap(raw0+traveled);
            err = wrap(rawTarget-current);
            assert(abs(err-(90-traveled))<1e-10);
            for lag = [0 5 10 20]
                mapYaw = wrap(map0+max(0,traveled-lag));
                oldError = wrap(mapTarget-mapYaw);
                assert(oldError>=err-1e-10);
                assert(rpm(oldError+1e-9)>=rpm(err-1e-9));
                checks=checks+1;
            end
        end
    end
end
% Actual capture ages, no reconstructing a raw angle that was not logged.
src = fullfile(fileparts(mfilename('fullpath')), '..', 'right100_ccw_right100_can_fault_20261130', ...
    'live_state_20261130_093314_987', 'turn-fault-detail.json');
d = jsondecode(fileread(src));
t = d.s_begin_ms+d.trace.elapsed_ms;
assert(t-d.trace.terminal_source_ms==80 && t-d.s_link_yaw_stamp==3);
assert(rpm(90)==204 && rpm(50)<rpm(70) && rpm(0)==0);
fprintf('PASS %d HWT anchoring, wrap and delayed-angle checks\n',checks+2);
