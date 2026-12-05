% Use the two recorded raw->rough approach headings and fitted straight distances.
xy=[2119.3667 1201.4493 2160 240 90 -1; 350 240 376.5 1200 -90 -1];
reg=[1600 .24 .32;1600 .24 .40;1400 .48 .40;1400 .40 .32];
limit=tand(5); n=0;
for row=1:size(xy,1)
    z=xy(row,:); v=z(3:4)-z(1:2); L=norm(v);
    body=rot(-z(5))*v'/L;
    assert(axis_key(body,limit)==z(6));
    [prev,prev_len]=fit(L,1600,[2500 2500],[2500/12000 2500/12000]);
    trial=reg(2,:);
    [next,next_len]=fit(L,1600,trial(1)./(trial(2:3)+.4),trial(2:3));
    a=tail(prev,prev_len,body); b=tail(next,next_len,body);
    fprintf('leg %d angle offset %.3f deg: peak %.2f->%.2f mm/s, tail max drop from <=120 RPM %.2f->%.2f RPM/80ms\n',...
        row,atand(abs(body(2)/body(1))),prev(1),next(1),a,b);
    assert(b<a); n=n+1;
end
mix=[1 -1;-1 -1;1 1;-1 1]; % yaw wheel signs applied independently below.
yaw=[-1;1;-1;1];
for axis=1:4
    ref=[1 0;-1 0;0 1;0 -1]; d=ref(axis,:)';
    for angle=[-10,-5,-4,-2,0,2,4,5,10]
        for speed=[0,5,25,120,347,397]
            v=speed*rot(-angle)*d;
            assert(norm(rot(angle)*v-speed*d)<1e-10);
            base=v(1)*ones(4,1)+v(2)*[1;-1;-1;1];
            for pd=[-20 -5 0 5 20]
                held=base+max(-min(abs(base)),min(min(abs(base)),pd))*yaw;
                assert(all(base.*held>=-1e-9));
                if speed==0,assert(all(held==0));end
                assert(all(abs(held)<=speed*sqrt(2)+20+1e-10));
                n=n+1;
            end
        end
    end
end
assert(axis_key([1;tand(4)],limit)==1 && axis_key([1;tand(6)],limit)==0);
assert(axis_key([tand(4);-1],limit)==-2 && axis_key([1;1],limit)==0);
fprintf('PASS: %d near-axis braking and directional compensation checks\n',n);
function R=rot(h)
    R=[cosd(h) -sind(h);sind(h) cosd(h)];
end
function key=axis_key(v,ratio)
    if abs(v(2))<=ratio*abs(v(1)) && v(1)~=0,key=sign(v(1));
    elseif abs(v(1))<=ratio*abs(v(2)) && v(2)~=0,key=2*sign(v(2));else,key=0;end
end
function [p,T]=fit(L,cap,acc,blend)
    lo=0;hi=cap;
    for i=1:45
        v=(lo+hi)/2;q=ramp(v,acc,blend);
        if v*sum(q)/2>L,hi=v;else,lo=v;end
    end
    q=ramp(lo,acc,blend);
    T=ceil(1000*(L/lo+sum(q)/2))/1000;
    hi=lo;lo=0;
    for i=1:45
        v=(lo+hi)/2;q=ramp(v,acc,blend);
        if v*(T-sum(q)/2)>L,hi=v;else,lo=v;end
    end
    v=(lo+hi)/2;q=ramp(v,acc,blend);
    assert(abs(v*(T-sum(q)/2)-L)<1e-6);
    p=[v q blend];
end
function t=ramp(v,acc,blend)
    t=v./acc+blend; idx=v<=acc.*blend;
    t(idx)=2*sqrt(v*blend(idx)./acc(idx));
end
function worst=tail(p,T,d)
    peak=p(1); rise=p(2); fall=p(3); cruise=T-rise-fall;
    worst=0;
    for phase=(0:.005:.075)
        t=(rise+cruise-.16+phase):.08:(T+.18);
        x=area(t,rise,p(4),0,peak)+peak*max(0,min(cruise,t-rise))+area(t-rise-cruise,fall,p(5),peak,0);
        rpm=abs(d(1)+abs(d(2)))*diff(x)/.08/(pi*77/60);
        idx=rpm(1:end-1)<=120;
        q=-diff(rpm); if any(idx),worst=max([worst q(idx)]);end
    end
end
function x=area(t,d,b,v0,v1)
    t=max(0,min(d,t));b=min(b,d/2);
    x=v0*t+(v1-v0)*(t.^3-max(t-b,0).^3-max(t-(d-b),0).^3)/(6*b*(d-b));
end
