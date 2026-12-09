% Replay both rejected real yaw frames and equivalent bounded turn samples.
evidence = fullfile(fileparts(mfilename('fullpath')), '..', ...
    'right100_ccw_right100_20261130', 'readback_20261130_084949_538252', 'source-summary.json');
data = jsondecode(fileread(evidence));
prev = data.yaw_recent(2,:);
next = data.yaw_recent(1,:);
assert(next(1)-prev(1)==20);
assert(~allowed(prev,next,120));
assert(allowed(prev,next,280));
for dt = [1 10 20 40 80 119 399]
    for yaw = [-179.9 -10 0 179.9]
        for direction = [-1 1]
            good = wrap(yaw+direction*(280*dt/1000));
            assert(allowed([1000 yaw],[1000+dt good],280));
            if dt <= 119
                jump = wrap(yaw+direction*(280*dt/1000+1.1));
                assert(~allowed([1000 yaw],[1000+dt jump],280));
            end
        end
    end
end
assert(allowed([20 9],[20 9],280));
assert(~allowed([20 9],[20 9.01],280));
assert(~allowed([20 9],[19 9],280));
assert(~allowed([20 9],[420 9],280));
assert(~allowed([20 9],[40 181],280));
assert(~allowed([20 9],[40 NaN],280));
fprintf('Field pair: %.6f deg -> %.6f deg in %.0f ms, old reject/new accept\n',prev(2),next(2),next(1)-prev(1));
fprintf('PASS 112 yaw-gate checks\n');

function yes=allowed(old,new,rate)
    dt=new(1)-old(1);
    change=abs(wrap(new(2)-old(2)));
    yes=isfinite(new(2)) && abs(new(2))<=180 && dt>=0 && dt<400 && ...
        ((dt==0 && change<=.001) || (dt>0 && change<=rate*dt/1000+1));
end

function angle=wrap(angle)
    angle=mod(angle+180,360)-180;
end
