% V1.19.10 synthetic F-frame geometry and motion model. No vehicle feedback.
clear;
c.batch = .08;
c.half = [141.5,127];
c.position = 5;
c.heading = 1;
c.tracking = 2;
c.radius = norm(c.half)+c.position+c.tracking;
c.boxes = [550,550,1000,1000; 550,1400,1000,1850;
    1400,550,1850,1000; 1400,1400,1850,1850;
    0,910,150,1490; 910,2250,1490,2400];
c.wheel = 60/(pi*77);
c.arm = 209;
c.wheelLimits = [620,1000,4500];
c.linear = [1697.0563,2500,12000];
c.angular = [pi/2,pi,8*pi];
c.speed = 400;

outer = [9,0,4,5];
outerPoints = centers(outer);
outerPoints(1,2) = 680;
for reverse = 0:1
    ids = outer;
    p = outerPoints;
    if reverse, ids = fliplr(ids); p = flipud(p); end
    for sign = [-1,1]
        [status,gap,speed] = model(ids,p,90,sign,c,[2,3]);
        assert(strcmp(status,'dual blend'),'%s',status);
        fprintf('PASS outer %s yaw %+d: clearance >= %.2f mm, joins %.2f/%.2f mm/s\n', ...
            num2str(ids),sign*180,gap,speed);
    end
end

ids = [7,12,14,4];
p = centers(ids);
assert(strcmp(model(ids,p,90,-1,c,[2,3]),'non-outer corner'));
assert(endpointFallback(p,90,-1,c));
fprintf('PASS central cross rejected, clear endpoint fallback selected\n');

ids = outer;
p = centers(ids);
blocked = c;
blocked.boxes(end+1,:) = [0,0,480,480];
assert(strcmp(model(ids,p,90,1,blocked,[2,3]),'corner hull blocked'));
assert(~endpointFallback(p,90,1,blocked));
fprintf('PASS occupied corner rejected, blocked endpoint fallback rejected\n');

% A compressed waypoint pair isolates the trim/runout refusal from occupancy.
p = [240,600;240,240;259,240;259,600];
assert(strcmp(model(ids,p,90,-1,c,[2,3]),'insufficient runout'));
assert(endpointFallback(p,90,-1,c));
fprintf('PASS 19 mm corner spacing rejected, clear endpoint fallback selected\n');

% Outer corners can be individually feasible yet the existing full-radius
% tail certificate fails close to the white processing station reservation.
ids = [14,4,0,10];
assert(strcmp(model(ids,centers(ids),90,-1,c,[2,3]),'line or yaw tail blocked'));
fprintf('PASS outer pair with unsafe post-turn tail rejected\n');

ids = [14,4,2,12,10];
p = centers(ids);
p(end,:) = [376.5,1200];
[status,gap,join] = model(ids,p,90,-1,c,[2,3]);
assert(strcmp(status,'dual blend'));
assert(priority(ids,p,90,-1,c)==2);
centerCut = p(4,:)+160*[0,-1;0,-2/3;0,-1/3;-1/3,0;-2/3,0;-1,0];
assert(sweep(centerCut,c.radius,c.boxes,7)<=0);
assert(strcmp(model([14,ids],[[2120,1260];p],90,-1,c,[3,4]),'dual blend'));
fprintf('PASS 14→4→2→12→10, moving yaw on 4/2: clearance %.2f mm, joins %.2f/%.2f mm/s\n',gap,join);
fprintf('PASS raw station prefix and stopped center cross; full-radius center cut refused\n');

ids = [14,4,2];
p = [2160,1200;2160,240;1200,240];
assert(priority(ids,p,90,-1,c)==1);
fprintf('PASS single natural corner 4 selects first 90 at start, second 90 moving\n');

ids = [14,10];
p = [2160,1200;376.5,1200];
assert(priority(ids,p,90,-1,c)==0);
fprintf('PASS direct 14→10 route without natural corners selects two endpoint turns\n');
fprintf('PASS: 5 moving pairs, 4 rejected pair cases, and fallback priority 2 > 1 > 0; MATLAB %s\n',version('-release'));

f=@(x) mod(x+180,360)-180;
for step=[-90 90]
    initial=170;
    previous=f(initial+step);
    final=f(previous+step);
    released=false;
    for lag=[8 2 .6 -12]
        yaw=f(previous+lag);
        if abs(f(previous-yaw))<=1, released=true; end
        target=previous;
        if released, target=final; end
        if lag>1, assert(target==previous); end
        if lag<=1, assert(target==final); end
    end
end
fprintf('PASS: live first-to-second 90 degree handoff, wraparound, and sticky release\n');

function p = centers(ids)
    row = floor(ids(:)/5);
    col = mod(ids(:),5);
    col(mod(row,2)==1) = 4-col(mod(row,2)==1);
    p = 480*([col,row]+.5);
end

function [status,margin,join] = model(ids,p,heading,sign,c,nodes)
    status = 'non-outer corner';
    margin = -Inf;
    join = zeros(1,numel(nodes));
    grid = centers(ids(nodes));
    if ~all(any(grid==240 | grid==2160,2)), return; end
    d = diff(p);
    len = vecnorm(d,2,2);
    u = d./len;
    status = 'non-perpendicular corner';
    if any(abs(sum(u(nodes-1,:).*u(nodes,:),2)) > 1e-9), return; end
    trim = zeros(size(p,1),1);
    trim(nodes) = min(160,.4*min(len(nodes-1),len(nodes)));
    straightLen = len-trim(1:end-1)-trim(2:end);
    status = 'insufficient runout';
    if any(trim(nodes)<8) || any(straightLen(nodes)<12*(c.batch+36*c.batch/2)+c.tracking), return; end

    margin = Inf;
    status = 'corner hull blocked';
    for k = 1:numel(nodes)
        i = nodes(k);
        control = p(i,:)+trim(i)*[-u(i-1,:); -2*u(i-1,:)/3; -u(i-1,:)/3; ...
            u(i,:)/3; 2*u(i,:)/3; u(i,:)];
        gap = sweep(control,c.radius,c.boxes,7);
        if gap<=0, return; end
        margin = min(margin,gap);
        join(k) = cornerJoin(control,sign*90,c);
    end

    status = 'line or yaw tail blocked';
    starts = p(1:end-1,:)+trim(1:end-1).*u;
    ends = p(2:end,:)-trim(2:end).*u;
    for k = 1:numel(len)
        extent = c.radius;
        if k<nodes(1), extent = bodyExtent(heading,c); end
        gap = sweep([starts(k,:);ends(k,:)],extent,c.boxes,7);
        if gap<=0, return; end
        margin = min(margin,gap);
    end

    status = 'limits or velocity seam';
    waypointSpeeds = zeros(size(p,1),1);
    waypointSpeeds(nodes) = join;
    if any(join==0), return; end
    for k = 1:numel(len)
        if ~fitLine(straightLen(k),waypointSpeeds(k),waypointSpeeds(k+1),c), return; end
    end
    yaws = heading+sign*(0:90:90*numel(nodes));
    if numel(nodes)==1
        assert(all(diff(yaws)==sign*90));
        status = 'single blend';
        return;
    end
    assert(all(diff(yaws)==sign*90) && abs(yaws(end)-yaws(1))==180);
    status = 'dual blend';
end

function result = priority(ids,p,heading,direction,c)
    result = -1;
    for first = 2:numel(ids)-2
        for second = first+1:numel(ids)-1
            for sign = [direction,-direction]
                if strcmp(model(ids,p,heading,sign,c,[first,second]),'dual blend')
                    result = 2;
                    return;
                end
            end
        end
    end
    if sweep(p(1,:),c.radius+.5,c.boxes,0)>0
        for node = 2:numel(ids)-1
            for sign = [direction,-direction]
                if strcmp(model(ids,p,heading+sign*90,sign,c,node),'single blend')
                    result = 1;
                    return;
                end
            end
        end
    end
    if endpointFallback(p,heading,direction,c), result = 0; end
end

function extent = bodyExtent(yaw,c)
    shape = abs(cosd(yaw))*c.half+abs(sind(yaw))*fliplr(c.half);
    extent = shape+norm(c.half)*deg2rad(c.heading)+c.position+c.tracking;
end

function margin = sweep(p,extent,boxes,depth)
    lo = min(p,[],1)-extent;
    hi = max(p,[],1)+extent;
    boxMargin = max([lo-boxes(:,3:4),boxes(:,1:2)-hi],[],2);
    margin = min([lo,2400-hi,boxMargin']);
    if margin>0 || depth==0, return; end
    left = p;
    right = p;
    for k = 2:size(p,1)
        p = (p(1:end-1,:)+p(2:end,:))/2;
        left(k,:) = p(1,:);
        right(end-k+1,:) = p(end,:);
    end
    margin = min(sweep(left,extent,boxes,depth-1),sweep(right,extent,boxes,depth-1));
end

function join = cornerJoin(p,yaw,c)
    v = 5*diff(p);
    a = 4*diff(v);
    j = 3*diff(a);
    m = [max(vecnorm(v,2,2)),max(vecnorm(a,2,2)),max(vecnorm(j,2,2))];
    phi = abs(deg2rad(yaw))*[1.875,10*sqrt(3)/3,60];
    body = [m(1),m(2)+phi(1)*m(1),m(3)+2*phi(1)*m(2)+(phi(2)+phi(1)^2)*m(1)];
    wheel = c.wheel*(sqrt(2)*body+c.arm*phi);
    bound = [m./c.linear; phi./c.angular; wheel./c.wheelLimits];
    bound(:,2) = sqrt(bound(:,2));
    bound(:,3) = bound(:,3).^(1/3);
    time = c.batch*ceil(max([bound(:);m(1)/c.speed;2.08])/c.batch);
    bisector = (v(1,:)+v(end,:))/norm(v(1,:)+v(end,:));
    join = 0;
    if norm(p(end,:)-p(1,:))/time >= 12
        join = norm(v(1,:))/time;
        assert(abs(norm(v(end,:))/time-join)<1e-9 && all(v*bisector'>0));
        assert(norm(a(1,:))+norm(a(end,:))<1e-9);
        assert(all([m;phi;wheel]./[time,time^2,time^3]<=[c.linear;c.angular;c.wheelLimits],'all'));
    end
end

function ok = fitLine(lengthMm,initial,final,c)
    ok = false;
    for ramp = c.batch*[5,8,10,15,20,25,30,40]
        cruiseTime = c.batch*(0:200);
        cruise = (lengthMm-ramp*(initial+final)/2)./(cruiseTime+ramp);
        change = cruise-min(initial,final);
        if any(cruise>=max(initial,final) & cruise<=c.speed & ...
                1.5*change<=ramp*c.linear(2) & 6*change<=ramp^2*c.linear(3) & ...
                c.wheel*sqrt(2)*1.5*change<=ramp*c.wheelLimits(2) & ...
                c.wheel*sqrt(2)*6*change<=ramp^2*c.wheelLimits(3))
            ok = true;
            return;
        end
    end
end

function ok = endpointFallback(p,heading,sign,c)
    ok = false;
    for direction = [sign,-sign]
        if sweep(p(1,:),c.radius+.5,c.boxes,0)<=0 || sweep(p(end,:),c.radius+.5,c.boxes,0)<=0
            continue;
        end
        ext = bodyExtent(heading+90*direction,c);
        gaps = zeros(size(p,1)-1,1);
        for k = 1:numel(gaps)
            gaps(k) = sweep(p(k:k+1,:),ext,c.boxes,7);
        end
        if all(gaps>0)
            ok = true;
            return;
        end
    end
end
