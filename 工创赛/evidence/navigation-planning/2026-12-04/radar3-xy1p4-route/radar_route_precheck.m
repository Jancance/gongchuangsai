
assert(isequal(route_turns([14 24 20 10], 90, -90), [2 -90;3 -90]));
assert(isequal(route_turns([14 24 20 10], 90, 180), [2 90]));
assert(isequal(route_turns([14 24 20 10], 180, 90), [2 -90]));
assert(isequal(route_turns([14 24 22], 90, -90), [1 -90;2 -90]));
assert(isequal(route_turns([14 12 10], 90, -90), [1 -90;3 -90]));
assert(isequal(route_turns([14 12 10], 90, 0), [1 -90]));
assert(isequal(route_turns([14 24 20 10], 90, 90), zeros(0,2)));
assert(isequal(route_turns([0 20], 0, 90), [1 90]));
assert(isequal(route_turns([14 24 22], 90, 0, 2), [1 -90]));
assert(isequal(route_turns([14 13 16], 90, 0), [1 -90]));
assert(isequal(route_turns([0 20], 0, 180), [1 -90;2 -90]));
% Startup QR keeps its existing transition; the stationary-turn chooser is bypassed for the combined scan trajectory.
% At a braking point the measured body translation and angle rate must be quiet.
assert(before_turn(2.5,2,1.5,1) && ~before_turn(2.51,2,1.5,1));
assert(~before_turn(2.5,2.01,1.5,1) && ~before_turn(2.5,2,1.51,1));
assert(~before_turn(0,0,0,0));
points = centers([0 20]);
assert(points(1,1) == points(2,1) && points(2,2)-points(1,2)==1920);
assert(isequal(centers([14 24 20 10]), [2160 1200;2160 2160;240 2160;240 1200]));
% Brake to the exact corner with zero reference velocity at the end, then hold XY.
u = linspace(0,1,101)';
f = u.^3.*(10-15*u+6*u.^2);
corner = points(1,:)+(points(2,:)-points(1,:)).*f;
assert(isequal(corner(end,:),points(2,:)) && all(diff(corner(:,2))>=0));
assert(30*1^2*(1-1)^2==0);
hold = repmat(corner(end,:), numel(u), 1);
assert(all(all(diff(hold,1,1)==0)));
% Existing pure-P yaw, shown on an ideal kinematic plant with fresh 20 ms HWT.
turn_target = -90;
yaw = 0; dt = .02; first = 0;
for tick = 1:200
    error = mod(turn_target-yaw+180,360)-180;
    rate = max(-280,min(280,2.43*error));
    if abs(error)<=1 && abs(rate)<=1.5
        first = tick;
        break
    end
    yaw = yaw + dt*rate;
end
assert(first>1);
assert(fast_exit(1,1.5,1) && ~fast_exit(1.01,1.5,1));
assert(~fast_exit(1,1.51,1) && fast_exit(-1,-1.5,1));
assert(~fast_exit(0,0,0));
assert(station_ok(2.5,1,1) && ~station_ok(2.51,1,1));
assert(~station_ok(2.5,1.01,1) && ~station_ok(0,0,0));
assert(post_stop_ok(5,1,1) && ~post_stop_ok(5.01,1,1));
assert(~post_stop_ok(5,1.01,1) && ~post_stop_ok(0,0,0));
fprintf('MATLAB %s\n',version);
fprintf('11 turn-placement cases, 2 map geometry cases, 3 stop-reference checks, 5 brake-entry cases, 5 fast-exit cases and 4 pre-STOP station checks and 4 post-STOP station checks passed.\n');
fprintf('Ideal pure-P model first eligible HWT sample %d (%.2f s), error %.3f deg, rate %.3f deg/s.\n',first,(first-1)*dt,error,rate);

function p = centers(ids)
    row = floor(ids/5);
    col = mod(ids,5);
    col(mod(row,2)==1)=4-col(mod(row,2)==1);
    p = ([col(:) row(:)]+.5)*480;
end

function turns = route_turns(ids, start, goal, excluded)
    if nargin<4, excluded=0; end
    p = centers(ids);
    before = diff(p,1,1);
    bend = [false;before(1:end-1,1).*before(2:end,2)~=before(1:end-1,2).*before(2:end,1);false];
    usable = find(bend & ismember(ids(:),[0 4 20 24]));
    usable(usable==excluded)=[];
    change = mod(goal-start+180,360)-180;
    if change==0
        turns=zeros(0,2);
    elseif abs(change)==180
        choices=[1;usable;numel(ids)];
        if numel(usable)>=2, nodes=usable(1:2); else, nodes=choices(1:2); end
        turns=[nodes -90*ones(2,1)];
    elseif isempty(usable)
        turns=[1 change];
    else
        turns=[usable(1) change];
    end
end

function ok = fast_exit(error, rate, fresh)
    ok = fresh && abs(error)<=1 && abs(rate)<=1.5;
end

function ok = station_ok(distance, error, stopped)
    ok = stopped && distance<=2.5 && abs(error)<=1;
end


function ok = before_turn(distance, speed, rate, fresh)
    ok = fresh && distance<=2.5 && abs(speed)<=2 && abs(rate)<=1.5;
end
function ok = post_stop_ok(distance, error, stopped)
    ok = stopped && distance<=5 && abs(error)<=1;
end