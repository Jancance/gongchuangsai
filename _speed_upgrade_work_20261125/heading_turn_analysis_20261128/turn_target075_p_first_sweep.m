% MATLAB precheck for the first tuning stage: D=0, scan P only.
% Plant assumptions and turn-control equations match turn_target075_envelope_sweep.m.
root = fileparts(mfilename('fullpath'));
outdir = fullfile(root,'target075_p_first_sweep');
if ~exist(outdir,'dir'), mkdir(outdir); end

speed = 190;
limits = [190,1000,12000];
pValues = [2.0 2.5 3.0];
kd = 0.0;
plant = [0.20 1.00 0.08; 0.40 0.90 0.16; 0.08 1.10 0.00];
sensorLag = 0.02;
directions = [-1 1];
targetDuration = 0.75;
profile = make_profile(90,limits);
caseRows = cell(numel(pValues)*size(plant,1)*numel(directions),15);
row = 0;
for pIndex = 1:numel(pValues)
    kp = pValues(pIndex);
    for plantIndex = 1:size(plant,1)
        for direction = directions
            row = row + 1;
            metric = simulate_turn(profile,speed,kp,kd,plant(plantIndex,1), ...
                plant(plantIndex,2),plant(plantIndex,3),sensorLag,direction);
            caseRows(row,:) = {kp,kd,plantIndex,plant(plantIndex,1),plant(plantIndex,2), ...
                plant(plantIndex,3),direction,profile.duration,metric(1),metric(2), ...
                metric(3),metric(4),metric(5),metric(6),metric(7)};
        end
    end
end

cases = cell2table(caseRows,'VariableNames',{'P','D','plant_case','motor_tau_s', ...
    'motor_gain','command_delay_s','direction','profile_reference_duration_s', ...
    'state','start_to_arrival_s','start_to_stopped_s','overshoot_deg', ...
    'final_error_deg','peak_rate_dps','peak_accel_dps2'});
writetable(cases,fullfile(outdir,'cases.csv'));

summaryRows = cell(numel(pValues),8);
for pIndex = 1:numel(pValues)
    selected = cases.P == pValues(pIndex);
    group = cases(selected,:);
    passed = group.state == 1;
    if any(passed)
        medianArrival = median(group.start_to_arrival_s(passed));
        worstStopped = max(group.start_to_stopped_s(passed));
    else
        medianArrival = NaN;
        worstStopped = NaN;
    end
    summaryRows(pIndex,:) = {pValues(pIndex),kd,height(group),sum(passed), ...
        medianArrival,worstStopped,max(group.overshoot_deg),all(passed) && ...
        all(group.start_to_stopped_s <= targetDuration)};
end
summary = cell2table(summaryRows,'VariableNames',{'P','D','case_count','completed_cases', ...
    'median_start_to_arrival_s','worst_successful_start_to_stopped_s','worst_overshoot_deg', ...
    'all_cases_meet_075s'});
writetable(summary,fullfile(outdir,'summary.csv'));

result = struct('matlab_version',version,'stage','proposed D=0 behavior, P-first scan', ...
    'product_compatibility','Current TurnBrake_Init clamps tail_kd below 100U to 300U. D=0 is a proposed candidate and is not permitted by the current product implementation.', ...
    'P_candidates',pValues,'D_fixed',kd,'speed_dps',speed,'profile_limits_dps_dps2_dps3',limits, ...
    'profile_reference_duration_s',profile.duration,'target_duration_s',targetDuration, ...
    'plant_tau_gain_delay',plant,'directions',directions,'sensor_lag_s',sensorLag, ...
    'settle_window_s',0.7,'software_terminal_definition','model arrival/low-speed condition held continuously for 0.7 s', ...
    'cases',table2struct(cases),'summary',table2struct(summary), ...
    'limitations',{{'Plant parameters are unchanged assumptions, not fitted measurements.', ...
    'Arrival means profile complete, absolute angle error <=0.8 deg, and absolute sensed rate <=1 deg/s.', ...
    'Stopped means the arrival condition remains true for the existing 0.7 s settle window.', ...
    'Does not model tire slip, load transfer, battery sag, CAN arbitration, or physical stop distance.', ...
    'A model pass is not hardware safety or vehicle acceptance.'}});
fid = fopen(fullfile(outdir,'result.json'),'w','n','UTF-8');
assert(fid >= 0); fwrite(fid,jsonencode(result),'char'); fclose(fid);

reportPath = fullfile(outdir,'REPORT.md');
fid = fopen(reportPath,'w','n','UTF-8');
assert(fid >= 0);
fprintf(fid,'# D=0 时 P 首阶段扫描\n\n');
fprintf(fid,'MATLAB %s。90° profile reference duration = %.5f s，目标为 %.2f s。\n\n', ...
    version,profile.duration,targetDuration);
fprintf(fid,'| P | D | 工况 | 完成 | 中位 START→到达 (s) | 成功工况最慢 START→终态 (s) | 最大超调 (°) | 全工况满足0.75s |\n');
fprintf(fid,'|---:|---:|---:|---:|---:|---:|---:|:---:|\n');
for k = 1:height(summary)
    fprintf(fid,'| %.1f | %.1f | %d | %d | %.3f | %.3f | %.3f | %s |\n', ...
        summary.P(k),summary.D(k),summary.case_count(k),summary.completed_cases(k), ...
        summary.median_start_to_arrival_s(k),summary.worst_successful_start_to_stopped_s(k), ...
        summary.worst_overshoot_deg(k),string(summary.all_cases_meet_075s(k)));
end
fprintf(fid,'\nAll direction/plant cases are retained in `cases.csv`. `summary.csv` and `result.json` contain the same aggregate and full machine-readable evidence.\n');
fprintf(fid,'\nThe user target is a completed 90-degree rotation within 0.75 s. The profile reference duration is not completion evidence. `start_to_arrival_s` is the modeled first time after the reference profile when angle error is <=0.8 degrees and sensed rate is <=1 degree/s. `start_to_stopped_s` is the modeled software terminal after that condition remains true for 0.7 s. The target is assessed against software terminal time. No limits or assumptions were relaxed.\n');
fprintf(fid,'In this scan, the 0.75 s target is mathematically unattainable under the retained 0.7 s dwell after the 0.74702 s reference profile. First arrival itself also exceeds 0.75 s in every completed case.\n');
fprintf(fid,'\nD=0 is a proposed candidate only. Current `TurnBrake_Init` clamps `tail_kd < 100U` to 300U, so current product code does not permit D=0.\n');
fprintf(fid,'\nPlant values are assumptions carried over from the envelope sweep. They are not measured vehicle dynamics. The result does not establish physical rotation time, safety, or field success.\n');
fprintf(fid,'\n需求核对：R `RUN-01/04/07`、`FIELD-06`、`PWR-01`；工程选择 E `MOT-02`、`RUN-06`；官方答疑 Q `FIELD-05`、`OBS-03`、`QR-04` 仍待确认。此次仅为 MATLAB 模型前置分析，不构成下载、实车或比赛验收证据。\n');
fclose(fid);

fprintf('D=0 P scan: profile %.5f s, target %.2f s, %d/%d cases completed.\n', ...
    profile.duration,targetDuration,sum(cases.state == 1),height(cases));
disp(summary);

function p = make_profile(distance,limits)
v=limits(1); a=limits(2); j=limits(3);
tj=min(a/j,sqrt(v/j)); ta=max(0,v/(j*tj)-tj);
tv=0; minDist=v*(2*tj+ta);
if distance>=minDist
    tv=(distance-minDist)/v;
else
    tj=a/j;
    if distance>=2*a*tj*tj
        ta=max(0,0.5*(sqrt(tj*tj+4*distance/a)-3*tj));
    else
        tj=(distance/(2*j))^(1/3); ta=0;
    end
    v=j*tj*(tj+ta);
end
d=[tj ta tj tv tj ta tj]; s=[1 0 -1 0 -1 0 1];
p.boundary=zeros(1,8); p.pos=zeros(1,8); p.speed=zeros(1,8); p.accel=zeros(1,8);
q=0; speed=0; accel=0; t=0;
for k=1:7
    p.boundary(k)=t; p.pos(k)=q; p.speed(k)=speed; p.accel(k)=accel;
    dt=d(k); jk=s(k)*j;
    q=q+speed*dt+0.5*accel*dt^2+jk*dt^3/6;
    speed=speed+accel*dt+0.5*jk*dt^2;
    accel=accel+jk*dt; t=t+dt;
end
p.boundary(8)=t; p.pos(8)=q; p.speed(8)=speed; p.accel(8)=accel; p.duration=t; p.jerk=s*j;
if ~(abs(q-distance)<0.01 && abs(speed)<0.01 && abs(accel)<0.01)
    error('Profile check failed.');
end
end

function [q,v,a,done] = sample_profile(p,t)
if t>=p.duration, q=p.pos(8); v=0; a=0; done=true; return; end
k=find(t<p.boundary(2:end),1,'first');
dt=t-p.boundary(k); jk=p.jerk(k);
q=p.pos(k)+p.speed(k)*dt+0.5*p.accel(k)*dt^2+jk*dt^3/6;
v=p.speed(k)+p.accel(k)*dt+0.5*jk*dt^2;
a=p.accel(k)+jk*dt; done=false;
end

function metric = simulate_turn(p,limit,kp,kd,tau,gain,delay,sensorLag,direction)
dt=0.01; maxSteps=1500; yaw=zeros(maxSteps,1); rate=zeros(maxSteps,1);
wheel=zeros(4,1); stable=0; overshoot=0; peakRate=0; peakAccel=0; prevRate=0;
settleDone=false; fault=false; finalError=NaN; arrivalTime=NaN;
rpmPerDps=1/(6*77/418); updatePeriod=0.07; stagger=0.02;
batchSteps=round(updatePeriod/dt); commandHistory=zeros(ceil(maxSteps/batchSteps),1); batchIndex=0;
for step=1:maxSteps
    now=(step-1)*dt; senseIndex=max(1,step-round(sensorLag/dt)); sensedYaw=yaw(senseIndex); sensedRate=rate(senseIndex);
    [refPos,refSpeed,~,profileDone]=sample_profile(p,now);
    observed=direction*sensedYaw; velocity=direction*sensedRate; remaining=90-observed;
    if observed>91 || observed< -2 || abs(sensedRate)>200, fault=true; break; end
    if profileDone
        goal=min(15,max(0,kp*remaining-kd*velocity));
    else
        goal=refSpeed+4*(refPos-observed-0.08*velocity)+0.3*(refSpeed-velocity);
        goal=min(limit,max(0,goal));
    end
    available=max(0,remaining-0.28*max(0,velocity));
    cap=sqrt(126.5625+2000*available)-11.25;
    goal=min(goal,max(0,cap));
    inArrival=(profileDone && abs(remaining)<=0.8 && abs(sensedRate)<=1.0);
    if inArrival && isnan(arrivalTime), arrivalTime=now; end
    if inArrival, stable=stable+dt; else, stable=0; end
    if stable>=0.7, settleDone=true; finalError=remaining; break; end
    if mod(step-1,batchSteps)==0
        maxRpm=floor(limit*rpmPerDps+1e-6);
        batchIndex=batchIndex+1; commandHistory(batchIndex)=min(maxRpm,floor(goal*rpmPerDps+1e-6));
    end
    for w=1:4
        held=0; deliveryTime=now-delay-stagger*(w-1);
        if deliveryTime>=0
            deliveredIndex=min(batchIndex,floor(deliveryTime/updatePeriod)+1);
            held=commandHistory(deliveredIndex);
        end
        wheel(w)=wheel(w)+(held*gain-wheel(w))*(dt/(tau+dt));
    end
    actualRate=direction*mean(wheel)/rpmPerDps;
    yaw(step+1)=yaw(step)+actualRate*dt; rate(step+1)=actualRate;
    overshoot=max(overshoot,direction*yaw(step+1)-90); peakRate=max(peakRate,abs(actualRate));
    peakAccel=max(peakAccel,abs((actualRate-prevRate)/dt)); prevRate=actualRate;
end
if ~settleDone && ~fault, fault=true; end
if settleDone
    finalError=90-direction*yaw(step); state=1; stoppedTime=(step-1)*dt;
else
    if ~isfinite(finalError), finalError=90-direction*yaw(step); end
    state=2; stoppedTime=NaN;
end
metric=[state,arrivalTime,stoppedTime,max(0,overshoot),finalError,peakRate,peakAccel];
end
