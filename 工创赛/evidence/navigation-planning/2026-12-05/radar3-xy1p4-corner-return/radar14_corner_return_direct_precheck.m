% Outer bends with one existing direct yaw loop (P=2.430, D=0) and fixed-heading return.
boxes = [550 550 1000 1000;550 1400 1000 1850;1400 550 1850 1000;1400 1400 1850 1850;
         0 910 150 1490;910 2250 1490 2400;960 480 1440 960;1440 960 1920 1440];
points = {[376.2 1201.4;350 2050;1190 2062], [375.6 1201.5;350 2050;1190 2062], ...
          [1191.6 2062.0;2160 2050;2120 1200], [2119.37 1201.45;2160 240;350 240], ...
          [2160 240;350 240;376.5 1200]};
headings = [-90 -90 180 90 0];
kp=2.43;
for i=1:length(points)
    pts=points{i}; heading=headings(i);
    [gap,C]=bend(pts,160,boxes);
    trim=160;
    if gap<=0
        trim=80;
        [gap,C]=bend(pts,trim,boxes);
    end
    assert(gap>0);
    assert(bend(pts,trim,[boxes;pts(2,:)-100 pts(2,:)+100])<=0);
    endTime=ceil(log(90/3)/kp/.08)*.08;
    minVelocity=inf; peakRpm=0;
    for t=-.08:.005:endTime+.24
        u=max(0,min(1,t/endTime));
        k=0:5; c=(u.^k.*(1-u).^(5-k).*[1 5 10 10 5 1])*C;
        k=0:4; v=(u.^k.*(1-u).^(4-k).*[1 4 6 4 1])*5*diff(C)/endTime;
        c=c+(t-u*endTime)*v;
        minVelocity=min(minVelocity,norm(v));
        for gain=[.75 1.15]
            a=heading-90*(1-exp(-gain*kp*max(0,t)));
            w=-kp*(90-abs(heading-a))*(t>=0);
            body=[cosd(a) sind(a);-sind(a) cosd(a)]*v';
            rpm=(sum(abs(body))+209*abs(deg2rad(w)))/(pi*77/60);
            peakRpm=max(peakRpm,rpm);
            assert(rpm<620);
            if t>endTime
                for offset=[-1 1]
                    angle=a+offset;
                    extent=abs([cosd(angle) sind(angle);sind(angle) cosd(angle)])*[141.5;127]+7;
                    lo=c-extent';hi=c+extent';
                    assert(min([lo 2400-hi max([boxes(:,1:2)-hi lo-boxes(:,3:4)],[],2)'])>0);
                end
            end
        end
    end
    assert(minVelocity>60 && peakRpm>195);
    fprintf('case %d trim %g mm, clearance %.2f mm, %.2f s, min %.1f mm/s, max %.1f RPM\n',...
            i,trim,gap,endTime,minVelocity,peakRpm);
end
for x=[150 2250]
    for angle=[179.75 180 180.25]
        for dx=[-.5 .5]
            for dy=[-2 2]
                assert(dock([x+dx 150+dy],angle,x,1));
            end
        end
    end
    assert(~dock([x 150],90,x,1) && ~dock([x 150],178,x,1));
    assert(~dock([x 150],180,x,0) && ~dock([x+10 150],180,x,1));
    assert(~dock([2400-x 150],180,x,1));
end
fprintf('PASS: direct yaw takes the final heading at bend entry, speed remains nonzero, both bays require STOP\n');

function [gap,C]=bend(pts,trim,boxes)
    d=diff(pts); d=d./vecnorm(d,2,2); p=pts(2,:);
    C=[p-[trim;2*trim/3;trim/3]*d(1,:);p+[trim/3;2*trim/3;trim]*d(2,:)];
    k=0:5;u=(0:32)'/32;
    xy=(u.^k.*(1-u).^(5-k).*[1 5 10 10 5 1])*C;
    reserve=hypot(141.5,127)+7+5*max(vecnorm(diff(C),2,2))/64;
    gap=min([xy(:);2400-xy(:)])-reserve;
    for i=1:size(xy,1)
        d=max([boxes(:,1:2)-xy(i,:);xy(i,:)-boxes(:,3:4)],0);
        n=size(boxes,1);
        gap=min([gap;vecnorm(max(d(1:n,:),d(n+1:end,:)),2,2)-reserve]);
    end
end

function ok=dock(p,angle,x,stopped)
    delta=abs(angle-180);
    extent=[141.5 127]*cosd(delta+1)+[127 141.5]*sind(delta+1)+5;
    ok=stopped && delta<=2 && all(abs(p-[x 150])+extent<=150);
end
