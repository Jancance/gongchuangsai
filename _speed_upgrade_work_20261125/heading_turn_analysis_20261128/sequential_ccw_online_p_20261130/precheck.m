% Pure P turn, with sequential CAN delivery and 200 wheel RPM cap.
% Motor lag, gain and added delay are assumptions, not fitted to this car.
% The P-only candidate sends integer RPM, including 1 RPM when outside the deadband.
here = fileparts(mfilename('fullpath'));
gains = [2.4 2.43 2.45];
rows = zeros(0,9);
for kp = gains
    for period = [77 88]
        for tau = [.04 .08 .20 .40]
            for motorGain = [.9 1 1.1]
                for extra = [0 40 80 160]
                    rows(end+1,:) = [kp period tau motorGain extra model(kp,period,tau,motorGain,extra)];
                end
            end
        end
    end
end
T = array2table(rows,'VariableNames',{'P','batch_period_ms','motor_tau_s','motor_gain', ...
    'extra_delay_ms','in_window_s','final_error_deg','peak_overshoot_deg','peak_body_dps'});
writetable(T,fullfile(here,'model_cases.csv'));
for kp = gains
    C=T(T.P==kp,:);
    pass=isfinite(C.in_window_s) & abs(C.final_error_deg)<=1 & C.peak_body_dps<=240;
    fprintf('P=%.2f: %d/96, worst overshoot %.3f deg, peak %.1f deg/s, median arrival %.2f s\n', ...
        kp,nnz(pass),max(C.peak_overshoot_deg),max(C.peak_body_dps),median(C.in_window_s(pass)));
end
assert(height(T)==288);
assert(goal_rpm(90,2.43)==198 && goal_rpm(90,2.45)==200 && goal_rpm(90,2.4)==195);
assert(goal_rpm(0.501,2.43)==1 && goal_rpm(0.5,2.43)==0);
base = T(T.P==2.4,:);
candidate = T(T.P==2.43,:);
% Retain baseline scenarios roughly consistent with the single field observation.
matched = abs(base.final_error_deg-0.396)<=0.65 & ...
    abs(base.peak_body_dps-231.384)<=35 & ...
    abs(base.in_window_s-1.203)<=0.4 & base.peak_overshoot_deg<=0.5;
assert(any(matched));
M=base(matched,:); C=candidate(matched,:);
fprintf('Roughly field-like baseline scenarios %d/96\n',height(C));
fprintf('P2.43 in window %d/%d, max peak %.2f dps, arrival %.2f..%.2f s\n', ...
    nnz(isfinite(C.in_window_s)&abs(C.final_error_deg)<=1),height(C), ...
    max(C.peak_body_dps),min(C.in_window_s),max(C.in_window_s));
fprintf('Peak rate increase %.2f..%.2f dps, arrival delta %.2f..%.2f s\n', ...
    min(C.peak_body_dps-M.peak_body_dps),max(C.peak_body_dps-M.peak_body_dps), ...
    min(C.in_window_s-M.in_window_s),max(C.in_window_s-M.in_window_s));
assert(all(C.peak_body_dps>M.peak_body_dps) && all(C.peak_body_dps<240) && all(abs(C.final_error_deg)<=1));

high=T(T.P==2.45,:); C=high(matched,:);
fprintf('P2.45 in window %d/%d, observed-like peak %.2f dps, arrival delta %.2f..%.2f s\n',nnz(abs(C.final_error_deg)<=1),height(C),max(C.peak_body_dps),min(C.in_window_s-M.in_window_s),max(C.in_window_s-M.in_window_s));

function rpm=goal_rpm(error,kp)
    scale=6*77/418;
    rpm=0;
    if error>0.5
        rpm=max(1,floor(min(200,kp*error/scale)+0.5));
    end
end

function out=model(kp,period,tau,gain,extra)
    n=18000;
    scale=6*77/418;
    angle=zeros(n+1,1); rate=angle; command=angle;
    wheel_delay=(0:3)*22;
    wheel_rate=zeros(1,4);
    rpm=0; staged=0; quiet=0;
    first=NaN;
    for k=1:n
        t=k-1;
        if mod(t,10)==0
            sample=max(1,k-20);
            err=90-angle(sample);
            vel=abs(rate(sample));
            rpm=goal_rpm(err,kp);
            if isnan(first) && abs(err)<=1 && vel<=3, first=t/1000; end
            if err<=0.8 && vel<=1, quiet=quiet+10; else, quiet=0; end
        end
        if mod(t,period)==0, staged=rpm; end
        command(k)=staged;
        idx=k-extra-wheel_delay;
        target=zeros(1,4);
        delivered=idx>=1;
        target(delivered)=command(idx(delivered))*scale;
        wheel_rate=wheel_rate+(gain*target-wheel_rate)*.001/(tau+.001);
        rate(k+1)=mean(wheel_rate);
        angle(k+1)=angle(k)+rate(k+1)*.001;
        if quiet>=300, break; end
    end
    if quiet<300, first=NaN; end
    out=[first 90-angle(k+1) max(0,max(angle)-90) max(rate)];
end
