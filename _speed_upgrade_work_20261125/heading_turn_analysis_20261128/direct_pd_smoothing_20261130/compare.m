% Compare damping and speed slew without changing the sequential CAN backend.
here = fileparts(mfilename('fullpath'));
live = fullfile(fileparts(fileparts(here)), 'turn_smooth_live_20261130');
wheelScale = 6*77/418;
settings = [0 Inf; 30 Inf; 50 Inf; 80 Inf; 0 500; 0 700; 0 900; 0 1200; 30 900; 50 900];
names = ["baseline"; "D30"; "D50"; "D80"; "down500"; "down700"; "down900"; "down1200"; "D30_down900"; "D50_down900"];
measured = {read_turn(live,'direct_pd_cw_01'), read_turn(live,'direct_pd_cw_02')};
replay = zeros(numel(names),6);
for i=1:numel(names)
    for run=1:2
        rows = measured{run};
        kp = [2.25 2.0];
        [track,modelPeak,recordedPeak] = replay_run(rows,kp(run),settings(i,:));
        assert(all(track>=0 & track<=120/wheelScale));
        assert(all(track(rows(:,2)<=.5)==0));
        near = track(rows(:,2)<=10);
        nearMax = NaN;
        if ~isempty(near), nearMax=max(near); end
        replay(i,3*run-2:3*run) = [modelPeak recordedPeak nearMax];
    end
end
summary = [table(names,settings(:,1),settings(:,2),'VariableNames',{'candidate','D_filter_ms','down_dps2'}), ...
    array2table(replay,'VariableNames',{'run1_model_step_rpm','run1_logged_step_rpm','run1_near_max_rpm', ...
    'run2_model_step_rpm','run2_logged_step_rpm','run2_near_max_rpm'})];

% Synthetic response over varied lags, gains, and delay, with the measured
% 77 ms batch period and 22 ms per wheel. No plant fit or arm model.
taus = [0.04 0.08 0.20 0.40];
gains = [0.9 1 1.1];
delays = [0 40 80 160];
result = zeros(numel(names)*numel(taus)*numel(gains)*numel(delays),8);
row = 0;
for i=1:numel(names)
    for tau=taus
        for gain=gains
            for delay=delays
                row=row+1;
                result(row,:)=[i tau gain delay simulate_turn(tau,gain,delay,settings(i,:))];
            end
        end
    end
end
model = array2table(result,'VariableNames',{'candidate_index','tau_s','gain','delay_ms', ...
    'first_target_s','end_error_deg','overshoot_deg','max_batch_step_rpm'});
base = model(model.candidate_index==1,:);
summary.nominal_in_window = zeros(numel(names),1);
summary.regressions = zeros(numel(names),1);
summary.max_over_deg = zeros(numel(names),1);
summary.median_first_window_s = nan(numel(names),1);
summary.median_command_step_rpm = zeros(numel(names),1);
for i=1:numel(names)
    cur = model(model.candidate_index==i,:);
    pass = abs(cur.end_error_deg)<=1 & isfinite(cur.first_target_s);
    basePass = abs(base.end_error_deg)<=1 & isfinite(base.first_target_s);
    summary.nominal_in_window(i)=nnz(pass);
    summary.regressions(i)=nnz(basePass & ~pass);
    summary.max_over_deg(i)=max(cur.overshoot_deg);
    summary.median_first_window_s(i)=median(cur.first_target_s(pass));
    summary.median_command_step_rpm(i)=median(cur.max_batch_step_rpm);
end
assert(height(base)==48 && summary.regressions(1)==0);
assert(all(abs(summary.run1_logged_step_rpm-60.4)<0.01 & abs(summary.run2_logged_step_rpm-67.3)<0.01));
% Verify the selected down-slew against the baseline on each synthetic plant.
selected = model(model.candidate_index==5,:);
assert(all(abs(selected.end_error_deg)<=1 & selected.overshoot_deg==0));
assert(all(selected.max_batch_step_rpm<=base.max_batch_step_rpm+1e-8));
assert(max(selected.first_target_s-base.first_target_s)<=0.011);
assert(all(replay(5,[1 4])<0.70*replay(1,[1 4])));
[atTarget,~] = control(0.5,100,120,100,0.01,2,[0 500]);
[near,~] = control(10,100,120,100,0.01,2,[0 500]);
[normal,~] = control(20,100,120,100,0.01,2,[0 500]);
assert(atTarget==0 && near==0 && normal==115);
writetable(summary,fullfile(here,'summary.csv'));
writetable(model,fullfile(here,'model_cases.csv'));
disp(summary);

function rows = read_turn(live,name)
    logs = dir(fullfile(live,name,'live','*','events.jsonl'));
    assert(numel(logs)==1);
    events = splitlines(string(fileread(fullfile(logs.folder,logs.name))));
    rows = zeros(0,4);
    for k=1:numel(events)
        if ~contains(events(k),'"kind": "telemetry"'), continue; end
        e=jsondecode(char(events(k)));
        r=e.record;
        if r.phase~=2 || ~ismember(r.backend_state,[5 6]) || ~r.source_valid, continue; end
        remaining=mod((r.yaw_mdeg-r.target_mdeg)/1000+180,360)-180;
        rows(end+1,:)=[r.tick_ms remaining -r.rate_mdps/1000 abs(r.correction_rpm)];
    end
    assert(size(rows,1)>=15 && all(diff(rows(:,1))>0));
end

function [track,modelPeak,recordedPeak] = replay_run(rows,kp,p)
    wheelScale=6*77/418;
    track=zeros(size(rows,1),1);
    filtered=0;
    speed=0;
    for k=2:size(rows,1)
        dt=(rows(k,1)-rows(k-1,1))/1000;
        [speed,filtered]=control(rows(k,2),rows(k,3),speed,filtered,dt,kp,p);
        track(k)=floor(speed/wheelScale*10+1e-6)/10;
    end
    % Keep the gap-to-go large enough to measure main-phase jerk proxies.
    k=find(rows(2:end,2)>10 & rows(1:end-1,2)>10);
    assert(~isempty(k));
    d=abs(diff(track)); modelPeak=max(d(k));
    d=abs(diff(rows(:,4))); recordedPeak=max(d(k));
end

function [speed,filtered] = control(remaining,rate,speed,filtered,dt,kp,p)
    filtered=filtered+(rate-filtered)*(dt/(dt+p(1)/1000));
    % At the target use immediate zero. Inside 10 degrees preserve the
    % firmware's raw-rate response and immediate downward changes.
    if remaining<=0.5
        speed=0;
        return
    end
    effectiveRate=filtered;
    if remaining<=10, effectiveRate=rate; end
    goal=min(120,max(0,kp*remaining-effectiveRate));
    if remaining>10 && isfinite(p(2))
        goal=max(goal,speed-p(2)*dt);
    end
    speed=min(goal,speed+500*dt);
end

function m=simulate_turn(tau,gain,delay,p)
    limit=12000;
    yaw=zeros(limit+1,1);
    rate=yaw;
    cmds=yaw;
    motor=zeros(1,4);
    speed=0;
    filtered=0;
    batch=0;
    quiet=0;
    peakStep=0;
    first=NaN;
    for k=1:limit
        t=k-1;
        if mod(t,10)==0
            source=max(1,k-20);
            remaining=90-yaw(source);
            v=rate(source);
            [speed,filtered]=control(remaining,v,speed,filtered,0.01,2,p);
            if isnan(first) && abs(remaining)<=1 && abs(v)<=3, first=t/1000; end
            if remaining<=0.8 && abs(v)<=1, quiet=quiet+10; else, quiet=0; end
        end
        if mod(t,77)==0
            next=floor(speed/(6*77/418)*10+1e-6)/10;
            peakStep=max(peakStep,abs(next-batch));
            batch=next;
        end
        cmds(k)=batch;
        for w=1:4
            index=k-delay-22*(w-1);
            target=0;
            if index>=1, target=cmds(index)*(6*77/418); end
            motor(w)=motor(w)+(gain*target-motor(w))*0.001/(tau+0.001);
        end
        rate(k+1)=mean(motor);
        yaw(k+1)=yaw(k)+rate(k+1)*0.001;
        if quiet>=700, break; end
    end
    if quiet<700, first=NaN; end
    m=[first 90-yaw(k+1) max(0,max(yaw(1:k+1))-90) peakStep];
end
