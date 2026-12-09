% Mirror the measured CW trace through CCW angle wrapping. This checks signs
% and the unchanged turn law; the trace does not model reverse-drive dynamics.
here=fileparts(mfilename('fullpath'));
T=readtable(fullfile(here,'..','sequential_p2400_settle300_20261130','trace.csv'));
wrap=@(x) mod(x+180,360)-180;
remaining=T.remaining_mdeg/1000;
progress=90-remaining;
bias=[0,147,-147,179,-179];
rr=6*77/418;
for s=[-1 1]
    for origin=bias
        yaw=wrap(origin+s*progress);
        actual=s*wrap(yaw-origin);
        error=90-actual;
        assert(max(abs(error-remaining))<1e-9);
        rpm=zeros(size(error)); outside=error>.5;
        rpm(outside)=s*max(1,floor(min(200,2.4*error(outside)/rr)+.5));
        assert(rpm(1)==s*195 && all(s*rpm>=0));
        if s<0, cw=rpm; else, assert(isequal(cw,-rpm)); end
        rate=s*abs(T.rate_mdps)/1000;
        quiet=error<=.8 & abs(rate)<=1;
        since=NaN; confirmed=NaN;
        for k=1:height(T)
            if ~quiet(k),since=NaN; continue;end
            if isnan(since),since=T.tick_ms(k);end
            if T.tick_ms(k)-since>=300,confirmed=T.tick_ms(k);break;end
        end
        assert(confirmed==74249 && rpm(k)==0);
    end
end
scale=2.4/rr;
assert(round(90*scale)==195 && round(45*scale)==98);
fprintf('10 direction/wrap cases passed: equal magnitude/opposite sign, 195 RPM at 90 deg, same 300 ms confirmation.\n');