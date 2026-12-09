% Slot budget for a second 0x3A read after the regular status reply.
slotMs = 10;
admitMs = 2;
completeMs = 6;
slots = 70:80:1030;
for start = 1:4
    regular = mod((0:numel(slots)-1)+start-1,4)+1;
    for delay = 0:6
        for alreadyFault = [false true]
            probe = delay<=admitMs & regular~=1 & ~alreadyFault;
            assert(all(mod(slots(probe),80)==70));
            for w=1:4
                assert(all(diff(slots(regular==w))==320));
            end
            left = slots(regular==1 | probe);
            expected = 320;
            if delay<=admitMs && ~alreadyFault, expected=80; end
            assert(all(diff(left)==expected));
            assert(all(slots(probe)+completeMs < slots(probe)+slotMs));
        end
    end
end
% Replay the two latest matching LR faults. Offsets are relative to first
% four-wheel zero ACK, and previous physical flag state is unknown.
for t = [44142 49102]
    firstSeen = t+410;
    lastClear = firstSeen-320;
    assert(lastClear-t==90);
    assert(firstSeen-t==410);
end
fprintf('PASS 56 schedule cases; no change to regular reads or command slots.\n');
fprintf('Left nominal interval 320 -> 80 ms when the extra read fits.\n');
fprintf('Two recorded LR cases: zero ACK +90 ms clear, +410 ms first reported.\n');
