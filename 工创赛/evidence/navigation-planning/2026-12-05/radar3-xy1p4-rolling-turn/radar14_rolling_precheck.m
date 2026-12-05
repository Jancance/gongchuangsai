% Captured zone 2 raw-to-rough radar line/turn points, mm.
pts=[2119.3667 1201.4493;2160 240;350 240;376.5 1200];
boxes=[550 550 1000 1000;550 1400 1000 1850;1400 550 1850 1000;1400 1400 1850 1850;...
       0 910 150 1490;910 2250 1490 2400;960 480 1440 960;1440 960 1920 1440];
base=[90 0]; n=0;
for i=1:2
    [ok,P,h,speed,yawRate,clearance,vr]=motion(pts(i:i+2,:),base(i),boxes);
    assert(ok && speed>12 && vr<620);
    angle=h-.08*yawRate; % small illustrative yaw lag, not measured
    for j=1:length(angle)
        x=P(j,:)';
        assert(norm(rotation(angle(j))*rotation(-angle(j))*x-x)<1e-9);
    end
    assert(max(abs(yawRate))<=90 && abs(yawRate(1))+abs(yawRate(end))<1e-9);
    assert(~motion(pts(i:i+2,:),base(i),[boxes;pts(i+1,:)-100 pts(i+1,:)+100]));
    fprintf('corner %d: min %.2f mm/s, max %.2f RPM, planning clearance %.2f mm\n',i,speed,vr,clearance);
    n=n+4;
end
fprintf('PASS: %d captured rolling-corner checks including blocked alternatives\n',n);
function [ok,P,h,minV,w,clearance,maxRpm]=motion(pts,start,boxes)
    d=diff(pts);d=d./vecnorm(d,2,2); p=pts(2,:);
    trim=160;
    C=[p-[trim;2*trim/3;trim/3]*d(1,:);p+[trim/3;2*trim/3;trim]*d(2,:)];
    k=0:5;u=(0:32)'/32;v=1-u;
    P=(u.^k.*v.^(5-k).*[1 5 10 10 5 1])*C;
    h=start-90*u.^3.*(10+u.*(6*u-15));
    k=0:4;
    V=(u.^k.*v.^(4-k).*[1 4 6 4 1])*5*diff(C)/2.08;
    w=-90*(30*u.^2-60*u.^3+30*u.^4)/2.08;
    minV=min(vecnorm(V,2,2));
    half=[141.5 127];
    pad=(5*max(vecnorm(diff(C),2,2))+norm(half)*1.875*pi/2)/64;
    clearance=Inf;maxRpm=0;
    for i=1:length(u)
        hd=h(i)+linspace(-9,9,181);
        ext=max([abs(cosd(hd(:))) abs(sind(hd(:)))]*[half(1) half(2);half(2) half(1)])+5+2+pad;
        lo=P(i,:)-ext;hi=P(i,:)+ext;
        margin=max([boxes(:,1:2)-hi;lo-boxes(:,3:4)],[],2); %#ok<NASGU>
        gaps=max([boxes(:,1:2)-hi lo-boxes(:,3:4)],[],2);
        clearance=min([clearance lo 2400-hi gaps']);
        turn=209*deg2rad(w(i));
        bv=rotation(-h(i))*V(i,:)';
        maxRpm=max(maxRpm,(sum(abs(bv))+abs(turn))/(pi*77/60));
    end
    ok=clearance>0;
end
function R=rotation(h)
    R=[cosd(h) -sind(h);sind(h) cosd(h)];
end
