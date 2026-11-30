% Direct yaw-rate P model. No real body response, CAN or STOP assumption.
clc
dt = .08;
kp = 2.430;
cornerHandoff = 1; % Offline handoff target for the modeled moving turn.
arrival = 2; % Existing final station-heading criterion; checked separately.
hold = [0,0; .3,-.3; -.3,.3; .301,0; -.301,0; 0,.301; 0,-.301; 1,0; 0,1];
assert(isequal(abs(hold(:,1))<=.3 & abs(hold(:,2))<=.3, ...
    logical([1,1,1,0,0,0,0,0,0]')));
stationErrors = [-2,2,-2.01,2.01];
assert(isequal(abs(stationErrors)<=arrival,logical([1,1,0,0])));
fprintf('Straight P/D deadband: +/-0.3 deg AND filtered +/-0.3 deg/s. Station criterion: +/-2 deg.\n');
fprintf('Offline moving-corner handoff objective: +/-%.1f deg.\n',cornerHandoff);

sampleSeconds = .020;
% Keep the 280 deg/s gate scoped to an active turn, including reverse yaw.
% A fixed-heading section keeps the original 120 deg/s gate.
for initialHeading = [0,179,-179]
    for speed = [232,-232,350,-350]
        afterHeading = wrap(initialHeading+speed*sampleSeconds);
        delta = wrap(afterHeading-initialHeading);
        assert(abs(delta-speed*sampleSeconds)<1e-9);
        normalOK = abs(delta)<=120*sampleSeconds+1;
        activeTurnOK = abs(delta)<=280*sampleSeconds+1;
        assert(~normalOK && activeTurnOK==(abs(speed)==232));
        fprintf('HWT %.2f -> %.2f: %+g deg/s, normal %d, active turn %d\n', ...
            initialHeading,afterHeading,speed,normalOK,activeTurnOK);
    end
end
assert(120*sampleSeconds+1==3.4 && abs(280*sampleSeconds+1-6.6)<1e-9);
angles = [90,-90];
offset = 173.5; % Synthetic HWT zero bias; forces an angle-wrap crossing.
wheel = [1,1,-209;1,-1,209;1,-1,-209;1,1,209]/(77*pi/60);
rpmCap = 680;
rpmTrim = max(vecnorm(wheel(:,1:2),2,2))*30;
rateCap = rad2deg((rpmCap-rpmTrim)/max(abs(wheel(:,3))));
assert(isequal(sign(wheel(:,3))',[-1,1,-1,1]));
assert(abs(mod(90+offset+180,360)-180)<100); % HWT crosses +180 on the positive turn.
fprintf('80 ms, P %.3f deg/s per deg, modeled handoff band +/-%.1f deg, cap %.1f deg/s\n',kp,cornerHandoff,rateCap);
for tau = [0,.04,.08,.12,.16]
    for direction = angles
        r = trace(0,direction,tau,offset,kp,cornerHandoff,rateCap,dt);
        assert(r.wrapCrossing == (direction>0));
        y0 = r.lastYaw;
        s = trace(y0,2*direction,tau,offset,kp,cornerHandoff,rateCap,dt);
        if tau==0
            assert(abs(r.firstInside-1.68)<1e-9 && abs(r.settled-1.76)<1e-9);
        end
        fprintf(['lag %.0f ms %+4.0f deg: first in band %.2f s, one zero/quiet frame %.2f s, ', ...
                 'two turns %.2f s, peak %.1f deg/s, peak discrete dv/dt %.1f deg/s^2\n'], ...
                 1000*tau,direction,r.firstInside,r.settled,r.settled+s.settled,r.peak,r.peakAccel);
    end
end

single = trace(0,180,0,offset,kp,cornerHandoff,rateCap,dt);
assert(abs(single.firstInside-2.0)<1e-9 && abs(single.settled-2.08)<1e-9);
fprintf('Single uninterrupted 180: ideal in-band %.2f s, with one quiet frame %.2f s\n',single.firstInside,single.settled);
unclamped = kp*90;
rpmTurn = max(abs(wheel*[0;0;deg2rad(unclamped)]));
assert(rpmTurn+rpmTrim<210 && rpmTurn+rpmTrim<rpmCap);
fprintf('Direct 90 degree turn: peak %.2f RPM; 30 mm/s XY adds up to %.2f RPM; total %.2f RPM\n',rpmTurn,rpmTrim,rpmTurn+rpmTrim);
fprintf('Direct startup step %.1f deg/s^2 and %.1f RPM/s; prior reference bounds 180 deg/s^2 and 1000 RPM/s\n', ...
    unclamped/dt,rpmTurn/dt);
movingRpmBound = rpmTurn+max(vecnorm(wheel(:,1:2),2,2))*430;
axisTranslationRpm = max(abs(wheel*[400;0;0]));
assert(rpmTurn+axisTranslationRpm>210 && movingRpmBound<rpmCap);
fprintf('Direct 90 plus translation: aligned 400 mm/s can require %.2f RPM; arbitrary-heading 400+30 bound %.2f RPM\n', ...
    rpmTurn+axisTranslationRpm,movingRpmBound);
% Four slots can have different translation vectors. One yaw scale keeps
% all slots within the wheel limit while preserving their XY contribution.
for direction=[-1,1]
    for speed=[0,400,1600,1700]
        heading=direction*45;
        yawError=direction*45;
        rotation=[cosd(heading),sind(heading);-sind(heading),cosd(heading)];
        slots=[speed+[0,-30,-60,-10]; [0,5,8,4]]+[30;0];
        translationRpm=sum(wheel(:,1:2).*(rotation*slots)',2);
        yawRpm=wheel(:,3)*deg2rad(kp*yawError);
        yawScale=max(0,min([1;(rpmCap-sign(yawRpm).*translationRpm)./abs(yawRpm)]));
        result=translationRpm+yawScale*yawRpm;
        assert(all(abs(translationRpm)<rpmCap) && all(abs(result)<=rpmCap+1e-9));
        assert(all(abs(result-yawScale*yawRpm-translationRpm)<1e-9));
        if speed==1700
            assert(max(abs(translationRpm+yawRpm))>rpmCap && yawScale<1);
            assert(abs(max(abs(result))-rpmCap)<1e-9);
        else
            assert(yawScale==1);
        end
        fprintf('Slot headroom: pose %+g deg, error %+g deg, XY %g+30 mm/s, max raw %.2f RPM, yaw scale %.6f, result %.2f RPM\n', ...
            heading,yawError,speed,max(abs(translationRpm+yawRpm)),yawScale,max(abs(result)));
    end
end
movingIdeal = trace(0,90,0,offset,kp,cornerHandoff,rateCap,dt);
movingLag = trace(0,90,.16,offset,kp,cornerHandoff,rateCap,dt);
fprintf('Movement yaw interval evidence: ideal fully quiet %.2f s, 160ms lag fixture %.2f s\n', ...
    movingIdeal.settled,movingLag.settled);

% Path-independent full-angle proof from current body and white/yellow map.
half = [141.5,127];
radius = norm(half)+5+2;
boxes = [550,550,1000,1000;550,1400,1000,1850;1400,550,1850,1000;1400,1400,1850,1850; ...
         0,910,150,1490;910,2250,1490,2400];
assert(gap([1200,1200],radius,boxes)>0);
assert(gap([2250,150],radius,boxes)<0);
fprintf('Full-angle swept radius with XY/tracking margins %.3f mm\n',radius);
outward = [240,240;2160,240;2160,2160;240,2160];
for i = 1:size(outward,1)
    c = outward(i,:);
    for mirror = 0:1
        dirs = diag(sign([1200,1200]-c));
        a = -dirs(1,:);
        b = dirs(2,:);
        if mirror, old = a; a = -b; b = -old; end
        p = c+160*[-a;-2*a/3;-a/3;b/3;2*b/3;b];
        assert(all(max(abs(p-c),[],1)<240));
        clearance=sweep(p,radius,boxes,7);
        assert(clearance>0);
        fprintf('Outer (%g,%g) direction %d trim 160: conservative gap %.3f mm\n',c,mirror,clearance);
    end
end
p = [1200,1200]+160*[0,-1;0,-2/3;0,-1/3;1/3,0;2/3,0;1,0];
assert(sweep(p,radius,boxes,7)<=0);
fprintf('Central cross full circle at center %.3f mm, central 160mm blend %.3f mm\n', ...
    gap([1200,1200],radius,boxes),sweep(p,radius,boxes,7));
assert(gap([1200,1200],radius,[boxes;1300,1190,1320,1210])<=0);
fprintf('PASS: direct moving-turn fixtures, straight deadband, wrapped rate gate, wheel limits and swept hulls\n');

function r = trace(start,target,tau,offset,kp,band,cap,dt)
    yaw=start;
    rate=0;
    priorCommand=0;
    r=struct('firstInside',Inf,'settled',Inf,'peak',0,'peakAccel',0,'lastYaw',yaw,'wrapCrossing',false);
    hwt = wrap(yaw+offset);
    for i=0:300
        mapYaw=wrap(hwt-offset);
        assert(abs(wrap(mapYaw-yaw))<1e-9);
        error=wrap(target-mapYaw);
        command=0;
        if abs(error)>band
            command=sign(error)*min(cap,kp*abs(error));
        elseif isinf(r.firstInside)
            r.firstInside=i*dt;
        end
        r.peak=max(r.peak,abs(command));
        r.peakAccel=max(r.peakAccel,abs(command-priorCommand)/dt);
        if command==0 && priorCommand==0 && abs(rate)<=1.5
            r.settled=i*dt;
            r.lastYaw=yaw;
            return;
        end
        % Exact integration of first-order speed response held at the command.
        if tau==0
            yaw=yaw+command*dt;
            rate=command;
        else
            moved = command*dt+(rate-command)*tau*(1-exp(-dt/tau));
            yaw=yaw+moved;
            rate=command+(rate-command)*exp(-dt/tau);
        end
        priorCommand=command;
        nextHwt=wrap(yaw+offset);
        r.wrapCrossing=r.wrapCrossing || abs(nextHwt-hwt)>180;
        hwt=nextHwt;
    end
    error('Direct P fixture did not settle');
end

function result = gap(p,radius,boxes)
    lo=min(p,[],1)-radius;
    hi=max(p,[],1)+radius;
    boxSeparation=max([lo-boxes(:,3:4),boxes(:,1:2)-hi],[],2);
    result=min([lo,2400-hi,boxSeparation']);
end

function result = sweep(p,radius,boxes,depth)
    result=gap(p,radius,boxes);
    if result>0 || depth==0, return; end
    left=p;
    right=p;
    for k=2:size(p,1)
        p=(p(1:end-1,:)+p(2:end,:))/2;
        left(k,:)=p(1,:);
        right(end-k+1,:)=p(end,:);
    end
    result=min(sweep(left,radius,boxes,depth-1),sweep(right,radius,boxes,depth-1));
end

function out = wrap(deg)
    out=mod(deg+180,360)-180;
end
