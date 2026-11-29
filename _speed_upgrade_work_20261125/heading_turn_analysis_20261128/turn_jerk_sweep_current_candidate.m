% MATLAB R2020a precheck for jerk-only changes to current TURN90PD2 candidate.
% The firmware profile and TurnBrake equations are reproduced; the wheel plant
% is an assumption reused from the earlier profile sweep, not a fitted model.
root=fileparts(mfilename('fullpath'));
outdir=fullfile(root,'jerk_sweep_current_candidate_20261129');
if ~exist(outdir,'dir'),mkdir(outdir);end

speed=190; accel=1000; jerkValues=[6000 8000 10000 12000 15000];
kp=2.75; kd=0; backendStartDelay=1.10;
plant=[0.20 1.00 0.08; 0.40 0.90 0.16; 0.08 1.10 0.00];
sensorLag=0.02; dt=0.01; updatePeriod=0.07; stagger=0.02;
rows=cell(0,18); cases=cell(0,18); rid=0; cid=0;
for jerk=jerkValues
    profile=make_profile(90,[speed accel jerk]);
    for plantId=1:size(plant,1)
        for direction=[-1 1]
            cid=cid+1;
            m=simulate_turn(profile,speed,kp,kd,plant(plantId,1), ...
                plant(plantId,2),plant(plantId,3),sensorLag,dt, ...
                updatePeriod,stagger,backendStartDelay,direction);
            cases(cid,:)={jerk,plantId,direction,plant(plantId,1), ...
                plant(plantId,2),plant(plantId,3),profile.duration, ...
                m.state,m.motion_to_target_s,m.motion_to_stable_s, ...
                m.motion_to_terminal_s,m.endpoint_error_deg,m.overshoot_deg, ...
                m.peak_rate_dps,m.peak_accel_dps2,m.peak_jerk_dps3, ...
                m.max_wheel_step_rpm,m.max_wheel_command_slew_rpm_s};
        end
    end
    subset=cases(end-5:end,:);
    state=cell2mat(subset(:,8)); pass=state==1;
    onTarget=cell2mat(subset(:,9)); stable=cell2mat(subset(:,10));
    terminal=cell2mat(subset(:,11)); err=cell2mat(subset(:,12));
    overshoot=cell2mat(subset(:,13)); peakRate=cell2mat(subset(:,14));
    peakAccel=cell2mat(subset(:,15)); peakJerk=cell2mat(subset(:,16));
    wheelStep=cell2mat(subset(:,17)); wheelSlew=cell2mat(subset(:,18));
    rid=rid+1;
    rows(rid,:)={jerk,profile.duration,profile.tj,sum(pass),numel(pass), ...
        median(onTarget(pass),'omitnan'),median(stable(pass),'omitnan'), ...
        median(terminal(pass),'omitnan'),max(abs(err)),max(overshoot), ...
        max(peakRate),max(peakAccel),max(peakJerk),max(wheelStep), ...
        max(wheelSlew),all(pass),backendStartDelay+median(onTarget(pass),'omitnan'), ...
        backendStartDelay+median(terminal(pass),'omitnan')};
end

summary=cell2table(rows,'VariableNames',{'jerk_dps3','profile_duration_s','jerk_rise_time_s', ...
    'completed_cases','total_cases','median_onset_to_target_s', ...
    'median_onset_to_stable_s','median_onset_to_terminal_s', ...
    'worst_abs_endpoint_error_deg','worst_overshoot_deg','max_peak_rate_dps', ...
    'max_peak_accel_dps2','max_peak_jerk_dps3','max_wheel_step_rpm', ...
    'max_wheel_command_slew_rpm_s','all_cases_complete', ...
    'median_start_to_target_s','median_start_to_terminal_s'});
caseTable=cell2table(cases,'VariableNames',{'jerk_dps3','plant_id','direction', ...
    'motor_tau_s','motor_gain','command_delay_s','profile_duration_s','state', ...
    'onset_to_target_s','onset_to_stable_s','onset_to_terminal_s', ...
    'endpoint_error_deg','overshoot_deg','peak_rate_dps','peak_accel_dps2', ...
    'peak_jerk_dps3','max_wheel_step_rpm','max_wheel_command_slew_rpm_s'});
writetable(summary,fullfile(outdir,'summary.csv'));
writetable(caseTable,fullfile(outdir,'cases.csv'));
result=struct('matlab_version',version,'method','current firmware reference profile and TurnBrake controller with an assumed delayed first-order wheel plant', ...
    'fixed_parameters',struct('angle_deg',90,'speed_dps',speed,'accel_dps2',accel, ...
        'P',kp,'D',kd,'backend_start_delay_s',backendStartDelay,'sensor_lag_s',sensorLag, ...
        'wheel_update_period_s',updatePeriod,'wheel_stagger_s',stagger), ...
    'jerk_values_dps3',jerkValues,'plant_tau_gain_delay',plant, ...
    'summary',table2struct(summary),'limitations',{{ ...
        'Wheel motor time constants, gains and command delays are assumed and reused from the prior sweep.', ...
        'The 1.10 second backend startup delay is an estimate from one field run; it is not a fitted constant.', ...
        'Yaw rate and wheel RPM are model outputs, not measured vehicle behavior.', ...
        'No tire slip, load transfer, battery sag, CAN arbitration or physical stopping distance is modeled.'}});
fid=fopen(fullfile(outdir,'result.json'),'w','n','UTF-8');
assert(fid>=0);fwrite(fid,jsonencode(result),'char');fclose(fid);
fprintf('jerk sweep completed: %d cases across %d candidates\n',height(caseTable),height(summary));
disp(summary);

function p=make_profile(distance,limits)
v=limits(1);a=limits(2);j=limits(3);
tj=min(a/j,sqrt(v/j));ta=max(0,v/(j*tj)-tj);tv=0;
minDist=v*(2*tj+ta);
if distance>=minDist
    tv=(distance-minDist)/v;
else
    tj=a/j;
    if distance>=2*a*tj*tj
        ta=max(0,0.5*(sqrt(tj*tj+4*distance/a)-3*tj));
    else
        tj=(distance/(2*j))^(1/3);ta=0;
    end
    v=j*tj*(tj+ta);
end
d=[tj ta tj tv tj ta tj];s=[1 0 -1 0 -1 0 1];
p.boundary=zeros(1,8);p.pos=zeros(1,8);p.speed=zeros(1,8);p.accel=zeros(1,8);
q=0;speed=0;accel=0;t=0;
for k=1:7
    p.boundary(k)=t;p.pos(k)=q;p.speed(k)=speed;p.accel(k)=accel;
    dt=d(k);jk=s(k)*j;
    q=q+speed*dt+0.5*accel*dt^2+jk*dt^3/6;
    speed=speed+accel*dt+0.5*jk*dt^2;
    accel=accel+jk*dt;t=t+dt;
end
p.boundary(8)=t;p.pos(8)=q;p.speed(8)=speed;p.accel(8)=accel;
p.duration=t;p.jerk=s*j;p.tj=d(1);
assert(abs(q-distance)<0.01 && abs(speed)<0.01 && abs(accel)<0.01);
end

function [q,v,done]=sample_profile(p,t)
if t>=p.duration,q=p.pos(8);v=0;done=true;return;end
k=find(t<p.boundary(2:end),1,'first');dt=t-p.boundary(k);jk=p.jerk(k);
q=p.pos(k)+p.speed(k)*dt+0.5*p.accel(k)*dt^2+jk*dt^3/6;
v=p.speed(k)+p.accel(k)*dt+0.5*jk*dt^2;done=false;
end

function m=simulate_turn(p,limit,kp,kd,tau,gain,delay,sensorLag,dt,updatePeriod,stagger,backendStartDelay,direction)
maxSteps=1500;yaw=zeros(maxSteps,1);rate=zeros(maxSteps,1);wheel=zeros(4,1);
stable=0;overshoot=0;peakRate=0;peakAccel=0;peakJerk=0;prevRate=0;prevAccel=0;
done=false;fault=false;endpoint=NaN;motionStart=NaN;targetTick=NaN;onTarget=NaN;onStable=NaN;onTerminal=NaN;
maxWheelStep=0;maxWheelSlew=0;lastCommand=zeros(4,1);
rpmPerDps=1/(6*77/418);batchSteps=round(updatePeriod/dt);
history=zeros(ceil(maxSteps/batchSteps),1);batchIndex=0;
for step=1:maxSteps
    now=(step-1)*dt;si=max(1,step-round(sensorLag/dt));sensedYaw=yaw(si);sensedRate=rate(si);
    profileTime=now-backendStartDelay;
    if profileTime<0,refPos=0;refSpeed=0;profileDone=false;
    else,[refPos,refSpeed,profileDone]=sample_profile(p,profileTime);end
    observed=direction*sensedYaw;velocity=direction*sensedRate;remaining=90-observed;
    if observed>91 || observed< -2,fault=true;break;end
    if profileDone,goal=min(15,max(0,kp*remaining-kd*velocity));
    else
        goal=refSpeed+4*(refPos-observed-0.08*velocity)+0.3*(refSpeed-velocity);
        goal=min(limit,max(0,goal));
    end
    available=max(0,remaining-0.28*max(0,velocity));
    cap=sqrt(2000*available);goal=min(goal,max(0,cap));
    if profileDone && abs(remaining)<=0.8 && abs(sensedRate)<=1.0
        stable=stable+dt;if isnan(targetTick),targetTick=now;end
    else,stable=0;end
    if stable>=0.7
        done=true;onStable=now;onTerminal=now;endpoint=90-direction*yaw(step);break;
    end
    if mod(step-1,batchSteps)==0
        batchIndex=batchIndex+1;rawRpm=floor(goal*rpmPerDps*10+1e-6)/10;
        history(batchIndex)=min(rawRpm,171.4);
    end
    nextWheel=zeros(4,1);
    for w=1:4
        deliveryTime=now-backendStartDelay-delay-stagger*(w-1);command=0;
        if deliveryTime>=0
            idx=min(batchIndex,floor(deliveryTime/updatePeriod)+1);
            if idx>0,command=history(idx);end
        end
        nextWheel(w)=command;
        wheel(w)=wheel(w)+(command*gain-wheel(w))*(dt/(tau+dt));
    end
    maxWheelStep=max(maxWheelStep,max(abs(nextWheel-lastCommand)));
    maxWheelSlew=max(maxWheelSlew,max(abs(nextWheel-lastCommand))/dt);lastCommand=nextWheel;
    actualRate=direction*mean(wheel)/rpmPerDps;
    yaw(step+1)=yaw(step)+actualRate*dt;rate(step+1)=actualRate;
    if isnan(motionStart) && abs(yaw(step+1)-yaw(1))>=0.5,motionStart=now;end
    overshoot=max(overshoot,direction*yaw(step+1)-90);peakRate=max(peakRate,abs(actualRate));
    accelNow=(actualRate-prevRate)/dt;peakAccel=max(peakAccel,abs(accelNow));
    peakJerk=max(peakJerk,abs((accelNow-prevAccel)/dt));prevAccel=accelNow;prevRate=actualRate;
end
if ~done && ~fault,fault=true;end
if ~done && ~isfinite(endpoint),endpoint=90-direction*yaw(min(step,maxSteps));end
if done && isfinite(motionStart)
    onTarget=max(0,targetTick-motionStart);onStable=max(0,onStable-motionStart);
    onTerminal=max(0,onTerminal-motionStart);
else
    onTarget=NaN;onStable=NaN;onTerminal=NaN;
end
m=struct('state',double(done),'motion_to_target_s',onTarget, ...
    'motion_to_stable_s',onStable,'motion_to_terminal_s',onTerminal, ...
    'endpoint_error_deg',endpoint,'overshoot_deg',max(0,overshoot), ...
    'peak_rate_dps',peakRate,'peak_accel_dps2',peakAccel,'peak_jerk_dps3',peakJerk, ...
    'max_wheel_step_rpm',maxWheelStep,'max_wheel_command_slew_rpm_s',maxWheelSlew);
end
