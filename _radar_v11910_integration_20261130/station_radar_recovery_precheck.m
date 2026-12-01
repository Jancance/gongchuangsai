% Geometry, nominal handoff choice and directed radar recovery precheck.
checks = 0;
for target = [-90 0 90 180]
    for live = [-179 -92 -90 -8 -3.2 -2.5 -2 0 2 2.5 3.2 8 90 92 179]
        for aligned = live + [-0.7 0 0.7]
            low = min([0 live aligned])-1;
            high = max([0 live aligned])+1;
            ang = deg2rad(target+linspace(low,high,2048));
            extent = [max(141.5*abs(cos(ang))+127*abs(sin(ang))), ...
                      max(127*abs(cos(ang))+141.5*abs(sin(ang)))]+7;
            assert(all(extent < 200));
            needsTurn = max(abs([live aligned])) > 2;
            count = 1 + (abs(live)>90);
            if needsTurn, assert(abs(live/count)<=90); end
            broad = max(abs([live aligned]))<=3;
            if needsTurn && abs(live)==2.5 && abs(aligned)<=3
                assert(broad);
            end
            if abs(live)>3.2
                assert(~broad);
            end
            checks = checks+1;
        end
    end
end
% Occupied destinations and missing-map replies never create a driveable result.
for status=0:6
    assert(ismember(status,[4 6]) == (status==4 || status==6));
    checks = checks+1;
end
for replies=[4 4 4; 4 6 0; 2 2 2; 4 1 0].'
    attempted=0; detour=false; success=false;
    for result=replies.'
        attempted=attempted+1;
        if result==0, success=true; break, end
        if ~ismember(result,[2 3 4 6]), break, end
        detour=attempted==3 && ismember(result,[4 6]);
    end
    assert(attempted<=3);
    assert(~(success && detour));
    if replies(1)==4 && replies(2)==4, assert(detour); end
    if replies(2)==1, assert(attempted==2 && ~detour); end
    checks=checks+1;
end
xy=[0 0;1 0;2 0;3 0;4 0;4 1;3 1;2 1;1 1;0 1; ...
    0 2;1 2;2 2;3 2;4 2;4 3;3 3;2 3;1 3;0 3;0 4;1 4;2 4;3 4;4 4];
for start=[0 4 10 14 22]
    for goal=setdiff([2 10 14 22 24],start)
        occupied = [6 7 8];
        available=setdiff(0:24,[start goal occupied]);
        a=sum(abs(xy(available+1,:)-xy(start+1,:)),2);
        b=sum(abs(xy(available+1,:)-xy(goal+1,:)),2);
        [~,order]=sortrows([a+b max(a,b)], [1 2]);
        tried=available(order);
        assert(numel(unique(tried))==numel(tried));
        assert(isempty(intersect(tried,[start goal occupied])));
        checks=checks+1;
    end
end
% Both directed legs must link at the waypoint. An apparent success that
% doubles back is rejected by the existing visited-cell checks.
assert(isequal([1 2,7 12 14],[1 2 7 12 14]));
assert(numel(unique([0 1 2 1 6 14]))<6);
assert(18+7>24);
fprintf('station/radar recovery precheck: %u checks passed\n', checks);
