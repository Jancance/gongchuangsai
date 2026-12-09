% Fixed-PD launch with sequential versus common trigger application.
% The sequential case retains down-slew. The synchronous case uses direct PD.
here = fileparts(mfilename('fullpath'));
rows = zeros(0,10);
for trigger = [-1 78 89]
    for tau = [.04 .08 .20 .40]
        for gain = [.9 1 1.1]
            for delay = [0 40 80 160]
                rows(end+1,:) = [trigger tau gain delay model_turn(trigger,tau,gain,delay)];
            end
        end
    end
end
T = array2table(rows,'VariableNames',{'trigger_ms','tau_s','gain','extra_delay_ms', ...
    'first_motion_s','first_target_s','end_error_deg','overshoot_deg','peak_dps','wheel_target_spread_rpm'});
writetable(T,fullfile(here,'model_cases.csv'));
for trigger = [-1 78 89]
    C = T(T.trigger_ms==trigger,:);
    text = sprintf('trigger %d ms: settled in window %d/48, onset median %.3f s, peak mismatch %.1f RPM, max overshoot %.3f deg', ...
        trigger,nnz(isfinite(C.first_target_s) & abs(C.end_error_deg)<=1),median(C.first_motion_s), ...
        max(C.wheel_target_spread_rpm),max(C.overshoot_deg));
    disp(text);
end
assert(min(120,max(0,2*90))==120 && min(120,max(0,2*20-100))==0);
assert(height(T)==144 && all(T.wheel_target_spread_rpm(T.trigger_ms>=0)==0));
assert(max(T.wheel_target_spread_rpm(T.trigger_ms<0))==108.5);
% Allow staging/trigger only for a current batch and a healthy actuator.
for mask = 0:15
    for healthy = [false true]
        for cancelled = [false true]
            for owned = [false true]
                allowed = mask==15 && healthy && ~cancelled && owned;
                assert(allowed == all([bitget(uint32(mask),1:4) healthy ~cancelled owned]));
            end
        end
    end
end

function out = model_turn(trigger,tau,gain,delay)
    n=12000; rpmScale=6*77/418;
    yaw=zeros(n+1,1); rate=yaw; history=yaw;
    motor=zeros(1,4); speed=0; held=0; quiet=0; spread=0;
    onset=NaN; first=NaN;
    period=77; application=(0:3)*22;
    if trigger>=0
        period=trigger+10;
        application=repmat(trigger,1,4);
    end
    for k=1:n
        t=k-1;
        if mod(t,10)==0
            sample=max(1,k-20);
            remaining=90-yaw(sample); v=rate(sample);
            desired=min(120,max(0,2*remaining-v));
            if remaining<=.5, desired=0; end
            if trigger<0 && remaining>10, desired=max(desired,speed-5); end
            speed=desired;
            if isnan(first) && abs(remaining)<=1 && abs(v)<=3, first=t/1000; end
            if remaining<=.8 && abs(v)<=1, quiet=quiet+10; else, quiet=0; end
        end
        if mod(t,period)==0, held=floor(speed/rpmScale*10+1e-6)/10; end
        history(k)=held;
        target=zeros(1,4);
        for w=1:4
            idx=k-delay-application(w);
            if idx>=1, target(w)=history(idx); end
            motor(w)=motor(w)+(gain*target(w)*rpmScale-motor(w))*.001/(tau+.001);
        end
        spread=max(spread,max(target)-min(target));
        rate(k+1)=mean(motor); yaw(k+1)=yaw(k)+rate(k+1)*.001;
        if isnan(onset) && yaw(k+1)>=.5, onset=t/1000; end
        if quiet>=700, break; end
    end
    if quiet<700, first=NaN; end
    out=[onset first 90-yaw(k+1) max(0,max(yaw(1:k+1))-90) max(rate(1:k+1)) spread];
end
