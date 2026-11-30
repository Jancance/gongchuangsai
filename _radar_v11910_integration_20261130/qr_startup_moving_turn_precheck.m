% Zone 2 radar F-frame startup, moving yaw and exact QR velocity seam.
clear
half=[141.5,127]; position=5; tracking=2; radius=norm(half)+position+tracking;
extentX=cosd(1)*half+sind(1)*fliplr(half)+position;
extentY=fliplr(extentX);
boxes=[550,550,1000,1000;550,1400,1000,1850;1400,550,1850,1000;
       1400,1400,1850,1850;0,910,150,1490;910,2250,1490,2400];
start=[150,150]; cell0=[240,240]; entry=(cell0-start)/norm(cell0-start);
assert(gap(start,radius,boxes,0)<0);
assert(gap([start;start+5*entry],extentX+1,boxes,7)>0);
for y=[350,300]
    active=boxes;
    if y==300, active(end+1,:)=[960,480,1440,960]; end % occupied cell 7
    p=[start;cell0;1040,y;1200,y;1360,y;2160,240;2160,1200;2120,1260];
    u=diff(p)./vecnorm(diff(p),2,2);
    len=vecnorm(diff(p),2,2);
    trim0=.4*len(1);
    c0=blend(cell0,u(1,:),u(2,:),trim0);
    assert(all(c0(:)>0 & c0(:)<480));
    turnGap=gap(c0,radius,active,7);
    assert(turnGap>0 && gap([start+5*entry;c0(1,:)],extentX+tracking,active,7)>0);
    [duration,join]=cornerTime(c0,90,680);
    [startTime,~]=fitLine(len(1)-trim0,0,join,680);
    assert(isfinite(startTime) && join>0);
    assert(all(abs(diff(p(3:5,1))-160)<1e-9) && all(p(3:5,2)==y));
    % With the stock trim the incoming short seam may require removing that blend.
    stockTrim=.4*160;
    [~,stockJoin]=cornerTime(blend(p(3,:),u(2,:),u(3,:),stockTrim),0,400);
    if y==350
        fprintf('Stock scan-entry join %.3f mm/s needs %.3f mm of 96 mm QR runout.\n',stockJoin,qrRampDistance(stockJoin,400));
    end
    trim=60; % Protect at least 100 mm for acceleration/deceleration at the exact QR seam.
    enter=blend(p(3,:),u(2,:),u(3,:),trim);
    leave=blend(p(5,:),u(4,:),u(5,:),trim);
    [~,enterJoin]=cornerTime(enter,0,400);
    [~,leaveJoin]=cornerTime(leave,0,400);
    [runout,~]=fitLine(len(2)-trim0-trim,join,enterJoin,680);
    assert(isfinite(runout));
    [seconds,ramp]=fitQr(160-trim,enterJoin,400);
    [leaveSeconds,leaveRamp]=fitQr(160-trim,400,leaveJoin);
    assert(seconds>ramp && leaveSeconds>leaveRamp && all([enterJoin,leaveJoin]>0));
    outer=blend(p(6,:),u(5,:),u(6,:),160);
    [~,outerJoin]=cornerTime(outer,0,680);
    assert(isfinite(fitLine(len(5)-trim-160,leaveJoin,outerJoin,680)));
    % The stock egress blend cannot brake on the remaining short last line.
    % The normal route instead stops at cell 14 before the station entry.
    egress=blend(p(7,:),u(6,:),u(7,:),.4*len(7));
    [~,egressJoin]=cornerTime(egress,0,680);
    assert(~isfinite(fitLine(.6*len(7),egressJoin,0,680)));
    assert(isfinite(fitLine(len(6)-160,outerJoin,0,680)));
    assert(isfinite(fitLine(len(7),0,0,680)));
    tail={[c0(end,:);enter(1,:)],enter,[enter(end,:);p(4,:)], ...
          [p(4,:);leave(1,:)],leave,[leave(end,:);outer(1,:)], ...
          outer,[outer(end,:);p(7,:)],[p(7,:);p(end,:)]};
    tailGap=min(cellfun(@(q)gap(q,radius,active,7),tail));
    fixedGap=min(cellfun(@(q)gap(q,extentY+tracking,active,7),tail));
    assert(fixedGap>0);
    if y==350
        assert(tailGap>0);
    else
        assert(tailGap<0 && gap(p(4,:),extentY+tracking,active,0)>29);
        % The conservative certificate rejects the moving-yaw version.
        assert(gap(cell0,radius+.5,active,0)>0);
    end
    fprintf(['QR y=%d: startup margin %.3f, blend starts (%.1f,%.1f), yaw gap %.3f mm, ' ...
        'turn %.3f s at %.3f mm/s seams, then %.3f s runout, QR %.0f mm/s, ' ...
        'full-radius tail gap %.3f mm, fixed +Y tail gap %.3f mm\n'], ...
        y,gap(start,extentX+1,active,0),c0(1,:),turnGap,duration,join,runout,400,tailGap,fixedGap);
    fprintf('  Scan shims %.0f mm trim, velocity seams %.3f / 400 / %.3f mm/s, QR ramp times %.3f / %.3f s\n', ...
        trim,enterJoin,leaveJoin,ramp,leaveRamp);
end
% Outer corners for the normal Zone 2 pre-QR approach.
assert(gap([240,240],radius,boxes,0)>0);
assert(gap([2160,240],radius,boxes,0)>0); % Bottom-right center clear.
assert(numel(unique([0:4 3 2]))<7); % Route via 4 and back to 2 repeats cells.
assert(gap([240,240;240,2160],extentX+tracking,boxes,7)<0); % Left station blocks cell 20 approach.
assert(gap([240,2160],radius,boxes,0)>0 && gap([2160,2160],radius,boxes,0)>0);
assert(gap([240,2160;2160,2160],extentX+tracking,boxes,7)<0); % Top cross to 24 blocked by station.
fprintf('PASS: nominal horizontal radar fixture, occupied-cell refusal, outer-corner eligibility. MATLAB %s\n',version('-release'));

function p=blend(center,a,b,trim)
    p=center+trim*[-a;-2*a/3;-a/3;b/3;2*b/3;b];
end
function margin=gap(p,extent,boxes,depth)
    lo=min(p,[],1)-extent; hi=max(p,[],1)+extent;
    margin=min([lo,2400-hi,max([lo-boxes(:,3:4),boxes(:,1:2)-hi],[],2)']);
    if margin>0 || depth==0, return; end
    left=p; right=p;
    for k=2:size(p,1)
        p=(p(1:end-1,:)+p(2:end,:))/2;
        left(k,:)=p(1,:); right(end-k+1,:)=p(end,:);
    end
    margin=min(gap(left,extent,boxes,depth-1),gap(right,extent,boxes,depth-1));
end
function [seconds,join]=cornerTime(p,yaw,cap)
    v=5*diff(p); a=4*diff(v); j=3*diff(a);
    m=[max(vecnorm(v,2,2)),max(vecnorm(a,2,2)),max(vecnorm(j,2,2))];
    phi=abs(deg2rad(yaw))*[1.875,10*sqrt(3)/3,60];
    rpm=60/(pi*77);
    if yaw~=0
        body=[m(1),m(2)+phi(1)*m(1),m(3)+2*phi(1)*m(2)+(phi(2)+phi(1)^2)*m(1)];
        wheel=rpm*(sqrt(2)*body+209*phi);
        bound=[m./[1200,2500,12000];phi./[pi/2,pi,8*pi];wheel./[620,1000,4500]];
        minTime=2.08;
    else
        wheel=rpm*[sum(max(abs(v),[],1)),max(sum(abs(a),2)),max(sum(abs(j),2))];
        bound=[m./[1697.0563,2500,12000];wheel./[620,1000,4500]];
        minTime=0;
    end
    bound(:,2)=sqrt(bound(:,2)); bound(:,3)=bound(:,3).^(1/3);
    edge=norm(v(1,:));
    edgeLimit=edge;
    if yaw==0, edgeLimit=1.5*(3*norm(p(2,:)-p(1,:))); end
    seconds=.08*ceil(max([bound(:);minTime;edgeLimit/cap])/.08);
    join=edge/seconds;
    assert(abs(norm(v(end,:))/seconds-join)<1e-9);
    assert(norm(a(1,:))+norm(a(end,:))<1e-8);
    assert(norm(p(end,:)-p(1,:))/seconds>=12);
end
function [seconds,cruise]=fitLine(len,from,to,cap)
    seconds=Inf; cruise=NaN;
    for ramp=.08*[5,8,10,15,20,25,30,40]
        t=.08*(0:200);
        speed=(len-ramp*(from+to)/2)./(t+ramp);
        change=speed-min(from,to);
        valid=find(speed>=max(from,to) & speed<=cap & ...
            1.5*change<=2500*ramp & 6*change<=12000*ramp^2,1);
        if ~isempty(valid) && 2*ramp+t(valid)<seconds
            seconds=2*ramp+t(valid); cruise=speed(valid);
        end
    end
end
function distance=qrRampDistance(initial,final)
    minimum=min(initial,final); change=400-minimum;
    distance=.5*(400+minimum)*max(1.5*change/2500,sqrt(6*change/12000));
end
function [seconds,ramp]=fitQr(len,initial,final)
    minimum=min(initial,final);
    change=400-minimum;
    minRamp=max(1.5*change/2500,sqrt(6*change/12000));
    assert(max(initial,final)==400 && len>=.5*(400+minimum)*minRamp);
    seconds=ceil(1000*(len+.5*change*minRamp)/400)/1000;
    ramp=2*(400*seconds-len)/change;
    assert(ramp>=minRamp && abs(400*seconds-.5*change*ramp-len)<1e-9);
end
