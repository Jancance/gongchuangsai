% Geometry and limits for the one-session right/CCW/right trial.
k = pi*77/60;
checks = 0;
for yaw0 = [-179 -90 0 90 179]
    r1 = [sind(yaw0),-cosd(yaw0)];
    r2 = [sind(yaw0+90),-cosd(yaw0+90)];
    assert(abs(dot(r1,r2)) < 1e-12 && abs(norm(r1+r2)*1000-sqrt(2)*1000) < 1e-8);
    for error = [0 .5 1 5 15 30 60 90]
        turn = min(210,round(2.5*error/(6*77/418)))*(error>.5);
        for offset = 0:5:355
            for speed = [0 30 250 500 750]
                a = [cosd(offset),sind(offset)];
                xy = speed*r2 + 30*a;
                theta = yaw0+90-error;
                f = (xy(1)*cosd(theta)+xy(2)*sind(theta))/k;
                l = (-xy(1)*sind(theta)+xy(2)*cosd(theta))/k;
                w = [f+l,f-l,f-l,f+l];
                rotation = turn*[-1 1 -1 1];
                scale = min(1,(210-abs(turn))/max(max(abs(w)),eps));
                result = scale*w+rotation;
                assert(max(abs(result))<=210+1e-10);
                assert(abs(dot(result,[-1 1 -1 1])/4-turn)<1e-10);
                checks=checks+1;
            end
        end
    end
end
% Direct P=2 XY correction, limited as a two-dimensional vector.
for errorXY = [50 20; -40 70; 3 4; 0 0]'
    target = 2*errorXY;
    velocity = target*min(1,30/max(norm(target),eps));
    assert(norm(velocity)<=30+1e-9);
    if norm(target)<=30, assert(isequal(velocity,target)); end
    checks=checks+1;
end
% A repeated timestamp cannot count as a second observation.
assert(~fault([244 248 241],[1 2 3],245,280));
assert(~fault([244 248 248 241],[1 2 2 3],245,280));
assert(fault([244 248 249],[1 2 3],245,280));
assert(fault([244 280],[1 2],245,280));
assert(~fault([225 233 228],[1 2 3],230,260));
assert(fault([225 233 234],[1 2 3],230,260));
assert(fault([225 260],[1 2],230,260));
fprintf('PASS %d geometry/mixer/correction/peak checks\n',checks+7);

function cut=fault(samples,stamp,soft,hard)
last=0; over=false; cut=false;
for i=1:numel(samples)
    if stamp(i)==last, continue; end
    last=stamp(i);
    cut=abs(samples(i))>=hard || (over && abs(samples(i))>soft);
    if cut, return; end
    over=abs(samples(i))>soft;
end
end
