% Compare command limits on recorded stationary-turn states. No vehicle plant is fitted.
here = fileparts(mfilename('fullpath'));
work = fileparts(fileparts(here));
live = fullfile(work,'turn_smooth_live_20261130');
profile = jsondecode(fileread(fullfile(work,'heading_turn_analysis_20261128', ...
    'smooth_profile_precheck_20261129','result.json')));
durationMs = profile.candidates(2).reference_duration_s * 1000;
lookahead = [0.28 0.30 0.32 0.34];
degPerRpm = 6*77/418;
tailLimitRpm = quantize(15/degPerRpm);

for n = 1:2
    run = fullfile(live,sprintf('settle_%02d',n));
    result = jsondecode(fileread(fullfile(run,'result.json')));
    result = result.results.results;
    assert(result.complete && result.locked_milli==2750 && result.locked_d_milli==0);
    f = dir(fullfile(run,'live','*','events.jsonl'));
    assert(numel(f)==1);
    rows = read_active(fullfile(f.folder,f.name));
    t = rows(:,1)-result.motion_start_tick;
    remaining = mod(rows(:,2)-rows(:,3)+180,360)-180;
    rate = -rows(:,4);
    logged = abs(rows(:,5));
    firstCommand = find(logged>0,1);
    crossing = find(remaining<0,1);
    assert(~isempty(firstCommand) && ~isempty(crossing) && logged(crossing)==0);

    % The 15 deg/s tail cap bounds every possible P/D-only command.
    mainPulse = (t>=0) & (t<t(crossing)) & (logged>tailLimitRpm+0.15);
    assert(any(mainPulse));
    % Latest visible command starts no earlier than profile start. Allow for sample age.
    tail = t>=t(firstCommand)+durationMs+30 & t>=0;
    oldTail = min(15,max(0,2.75*remaining));
    newTail = min(15,max(0,2.50*remaining));
    cap = @(h) quantize(min(171.4,sqrt(2000*max(0,remaining-h*max(0,rate)))/degPerRpm));
    oldCap = cap(lookahead(1));

    % HWT and command fields in TMQ are not necessarily from the same control update.
    compatible = logged<=oldCap+2;
    braking = t>=0 & t<t(crossing) & compatible;
    tailRows = tail & compatible;
    pDelta = min(quantize(oldTail/degPerRpm),oldCap)-min(quantize(newTail/degPerRpm),oldCap);
    assert(all(pDelta>=-1e-8) && any(tailRows));
    leadResult = repmat(struct('lookahead_s',0,'reduced_pre_crossing_samples',0, ...
        'largest_rpm_reduction',0,'first_change_after_motion_ms',[]),numel(lookahead),1);
    for k = 1:numel(lookahead)
        capped = min(logged,cap(lookahead(k)));
        diffRpm = logged-capped;
        changed = braking & diffRpm>2;
        leadResult(k).lookahead_s = lookahead(k);
        leadResult(k).reduced_pre_crossing_samples = nnz(changed);
        leadResult(k).largest_rpm_reduction = max([0;diffRpm(changed)]);
        leadResult(k).first_change_after_motion_ms = t(find(changed,1));
    end
    assert(leadResult(1).reduced_pre_crossing_samples==0);
    reports(n).run = n;
    reports(n).tail_command_limit_rpm = tailLimitRpm;
    reports(n).before_crossing_large_main_pulses_rpm = logged(mainPulse).';
    reports(n).incompatible_pre_crossing_samples = nnz(t>=0 & t<t(crossing) & ~compatible);
    reports(n).zero_at_first_crossing = logged(crossing)==0;
    reports(n).p2500_max_tail_command_reduction_rpm = max([0;pDelta(tailRows)]);
    reports(n).peak_visible_overshoot_deg = max(0,-min(remaining));
    reports(n).lead = leadResult;
end
f = fopen(fullfile(here,'result.json'),'w','n','UTF-8');
assert(f>=0);
fwrite(f,jsonencode(reports),'char');
fclose(f);
fprintf('PASS: fixed-state replay of two CW90 field logs, no plant model.\n');
disp(jsonencode(reports));

function rpm = quantize(rpm)
    rpm = floor(rpm*10+0.000001)/10;
end

function rows = read_active(path)
    lines = splitlines(string(fileread(path)));
    rows = zeros(0,5);
    for k = 1:numel(lines)
        if ~contains(lines(k),'"kind": "telemetry"'), continue; end
        event = jsondecode(char(lines(k)));
        r = event.record;
        if r.phase==2 && r.backend_active==1 && r.remote_state==2 && r.source_valid==1
            rows(end+1,:) = [r.tick_ms r.yaw_mdeg/1000 r.target_mdeg/1000 r.rate_mdps/1000 r.correction_rpm];
        end
    end
end
