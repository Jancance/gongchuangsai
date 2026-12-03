trace = fileread('trace.jsonl');
rows = strsplit(strtrim(trace), sprintf('\n'));
found = false; trip = false; shutdown = false;
for k = 1:numel(rows)
    frame = jsondecode(rows{k});
    if frame.g_region_departure_ms == 155801 && frame.g_test_tick - frame.g_region_departure_ms == 799
        assert(frame.g_chassis_auto_active == 0 && frame.s_can_valid == 15 && frame.g_safety_fault == 0);
        assert(frame.g_region_source_departure_nav_begin_ms == 0 && frame.g_region_source_departure_first_batch_ms == 0 && frame.g_region_source_departure_tx_ms == 0);
        found = true;
    end
    if frame.g_region_departure_ms == 155801 && frame.g_low_fault == 16
        trip = true;
        shutdown = shutdown || (frame.g_vm_test_request == 0 && frame.g_startup_axes_vm_request == 1 && frame.g_can_guard_cause == 1 && frame.g_safety_fault == 32);
    end
end
assert(found && trip && shutdown);
% Columns: current tick, commit, navigation start, first batch pending,
% first batch due, valid ACK. Zero navigation stamp represents no session.
timing = [
    156600 155801 0 0 0 0;
    156601 155801 0 0 0 0;
    165800 155801 0 0 0 0;
    165801 155801 0 0 0 0;
    159999 155801 158000 0 0 0;
    160000 155801 158000 0 0 0;
    160001 155801 158000 1 160040 0;
    160106 155801 158000 1 160040 1;
    160119 155801 158000 1 160040 0;
    160120 155801 158000 1 160040 0;
    32 4294967000 4294967200 1 5 0;
    85 4294967000 4294967200 1 5 0
];
expected = [0 0 0 19 0 20 0 0 0 16 0 16];
for k = 1:size(timing,1)
    now = timing(k,1); commit = timing(k,2); nav = timing(k,3);
    pending = timing(k,4); due = timing(k,5); ack = timing(k,6);
    fault = 0;
    if ~ack
        if ~nav
            if mod(now-commit,2^32) >= 10000, fault = 19; end
        elseif ~pending
            if mod(now-nav,2^32) >= 2000, fault = 20; end
        elseif mod(now-due,2^32) >= 80 && mod(now-due,2^32) < 2^31
            fault = 16;
        end
    end
    assert(fault == expected(k));
end
assert(60 + 6 < 80);
assert(1500 + 8000 < 10000 && 10000 + 2000 + 80 < 15000);
% Columns: prime, active chassis, arm VM, health, chassis stopped.
% An active chassis always enters the existing STOP path.
states = [1 1 1 1 0; 1 0 1 1 1; 1 0 0 1 1; 1 0 1 0 1;
          0 0 1 1 1; 1 0 1 1 0];
expectedStop = [1 0 1 1 0 1];
for k = 1:size(states,1)
    r = states(k,:);
    assert((r(1) && (r(2) || ~(r(3) && r(4) && r(5)))) == expectedStop(k));
end
fprintf('PASS field trace replay, 12 timing cases, 2 bounds and 6 stop policy cases.\n');
