% Compare faster launch and a direct PD step on the existing sequential backend.
% Fixed target P=2, D=1, normal down-slew 500 deg/s^2, 120 deg/s output cap.
here=fileparts(mfilename('fullpath'));
options=["rise500";"rise750";"rise1000";"first_step_only";"all_up_direct"];
rise=[500 750 1000 500 Inf];
firstOnly=[false false false true false];
wheelScale=6*77/418;
assert(abs(speed_step(90,0,0,0.01,500,false)-5)<1e-9);
assert(abs(speed_step(90,0,0,0.01,750,false)-7.5)<1e-9);
assert(speed_step(90,0,0,0.01,500,true)==120);
assert(speed_step(0.5,50,120,0.01,Inf,false)==0);
assert(speed_step(10,50,120,0.01,750,false)==0);
assert(speed_step(20,100,120,0.01,750,false)==115);
assert(floor(120/wheelScale*10+1e-6)/10==108.5);

cases=zeros(0,12);
for variant=1:numel(options)
 for tau=[0.04 0.08 0.2 0.4]
  for gain=[0.9 1 1.1]
   for delay=[0 40 80 160]
    outcomes=simulate(tau,gain,delay,rise(variant),firstOnly(variant));
    cases(end+1,:)=[variant tau gain delay outcomes];
   end
  end
 end
end
T=array2table(cases,'VariableNames',{'variant','tau_s','gain','delay_ms','onset_s','first_target_s', ...
    'end_error_deg','overshoot_deg','peak_dps','first_step_rpm','max_step_rpm','max_wheel_spread_rpm'});
original=T(T.variant==1,:);
summary=zeros(numel(options),9);
for variant=1:numel(options)
    C=T(T.variant==variant,:);
    ok=isfinite(C.first_target_s) & abs(C.end_error_deg)<=1;
    summary(variant,:)=[nnz(ok) median(C.onset_s-original.onset_s) median(C.first_target_s(ok)) ...
        max(C.overshoot_deg) max(C.first_step_rpm) max(C.max_step_rpm) ...
        median(C.max_wheel_spread_rpm) max(C.max_wheel_spread_rpm) max(C.peak_dps)];
end
S=[table(options,'VariableNames',{'candidate'}) array2table(summary,'VariableNames', ...
    {'in_window','median_onset_delta_s','median_to_window_s','max_overshoot_deg','max_first_step_rpm', ...
    'max_batch_step_rpm','median_wheel_spread_rpm','max_wheel_spread_rpm','max_peak_dps'})];
assert(height(original)==48 && height(T)==240);
assert(all(T.first_step_rpm(T.variant>=4)==108.5));
disp(S);
writetable(T,fullfile(here,'model_cases.csv'));
writetable(S,fullfile(here,'summary.csv'));

function command=speed_step(remaining,rate,previous,dt,rise,immediate)
    if remaining<=0.5
        command=0;
        return
    end
    target=min(120,max(0,2*remaining-rate));
    if remaining>10, target=max(target,previous-500*dt); end
    if immediate
        command=target;
    else
        command=min(target,previous+rise*dt);
    end
end

function result=simulate(tau,gain,delay,rise,firstOnly)
    % Model inputs deliberately vary plant gain, lag and transport delay.
    % Controller samples every 10 ms. Rounds of four sends are 77 ms with
    % 22 ms between consecutive wheels, as seen in the earlier BTQ logs.
    limit=12000;
    yaw=zeros(limit+1,1); rate=yaw; commandHistory=yaw; motor=zeros(1,4);
    command=0; batch=0; quiet=0; moved=false; firstStep=NaN;
    peakStep=0; peakSpread=0; firstTarget=NaN; onset=NaN;
    rpmScale=6*77/418;
    for k=1:limit
        t=k-1;
        if mod(t,10)==0
            sample=max(1,k-20);
            remaining=90-yaw(sample); v=rate(sample);
            command=speed_step(remaining,v,command,0.01,rise,firstOnly && ~moved);
            moved=moved || command>=0.1*rpmScale;
            if isnan(firstTarget) && abs(remaining)<=1 && abs(v)<=3, firstTarget=t/1000; end
            if remaining<=0.8 && abs(v)<=1, quiet=quiet+10; else, quiet=0; end
        end
        if mod(t,77)==0
            next=floor(command/rpmScale*10+1e-6)/10;
            if isnan(firstStep) && next>0, firstStep=next; end
            peakStep=max(peakStep,abs(next-batch));
            batch=next;
        end
        commandHistory(k)=batch;
        wheel=zeros(1,4);
        for i=1:4
            pos=k-delay-22*(i-1);
            if pos>=1, wheel(i)=commandHistory(pos); end
            motor(i)=motor(i)+(gain*wheel(i)*rpmScale-motor(i))*0.001/(tau+0.001);
        end
        peakSpread=max(peakSpread,max(wheel)-min(wheel));
        rate(k+1)=mean(motor);
        yaw(k+1)=yaw(k)+rate(k+1)*0.001;
        if isnan(onset) && yaw(k+1)>=0.5, onset=k/1000; end
        if quiet>=700, break; end
    end
    if quiet<700, firstTarget=NaN; end
    result=[onset firstTarget 90-yaw(k+1) max(0,max(yaw(1:k+1))-90) max(rate(1:k+1)) ...
        firstStep peakStep peakSpread];
end
