function check_route_shadow
% Fixed-input command shadow only. No vehicle plant or closed-loop prediction.
out=fileparts(mfilename('fullpath')); root=fileparts(fileparts(out));
input=fullfile(root,'_speed_upgrade_work_20261125','forward_baseline_analysis_20261128','result.json');
source=fullfile(root,'3.stm32f407工程','CHASSIS','USER','heading_controller.c');
data=jsondecode(fileread(input)); slopes=[10 20 40];
checks=0; summaries=struct([]); traces=struct([]);
for slope=slopes
    % HoldStepRoute boundaries, reset, no-op dt0 and unsigned tick wrap.
    for dt=[0 20 80 99 100]
        s=fresh; s.initialized=true; s.tick=1000;
        [z,ok,~,~,used]=step(s,0,-3,0,1000+dt,slope,20);
        assert(ok==(dt<100)); checks=checks+1;
        if dt<100
            assert(abs(z.cmd)<=slope*used/1000+1e-5); checks=checks+1;
        else
            assert(isequal(s,z)); checks=checks+1;
        end
    end
    s=fresh; s.initialized=true; s.tick=2^32-10;
    [z,ok,~,~,used]=step(s,0,-3,0,10,slope,20);
    assert(ok && used==20 && abs(z.cmd-slope*.02)<1e-5); checks=checks+1;
    [z,ok,~,~,used]=step(fresh,0,-3,0,99999,slope,20);
    assert(ok && used==20 && abs(z.cmd-slope*.02)<1e-5); checks=checks+1;
    [~,ok]=step(fresh,0,-10.01,0,0,slope,20); assert(~ok); checks=checks+1;
    [~,ok]=step(fresh,0,-10,0,0,slope,20); assert(ok); checks=checks+1;
    [~,ok]=step(fresh,0,0,2001,0,slope,20); assert(~ok); checks=checks+1;
    [~,ok]=step(fresh,0,0,0,0,slope,NaN); assert(~ok); checks=checks+1;
    [~,ok]=step(fresh,0,0,0,0,slope,Inf); assert(~ok); checks=checks+1;
    [z,ok]=step(fresh,0,-.3,.3,0,slope,20);
    assert(ok && z.cmd==0 && z.q==0); checks=checks+1;
    [z,ok]=step(fresh,179,-179,0,0,slope,20);
    assert(ok && z.cmd<0); checks=checks+1;
    % Quantizer has a 0.65 deci boundary and retains its previous state.
    s=fresh; s.initialized=true; s.cmd=single(.064); s.q=0;
    s.filtered=(single(2.75)*single(.31)-s.cmd)/single(.25);
    [z,~]=step(s,0,-.31,s.filtered,20,slope,20);
    assert(z.q==0); checks=checks+1;
    s.cmd=single(.066);
    s.filtered=(single(2.75)*single(.31)-s.cmd)/single(.25);
    [z,~]=step(s,0,-.31,s.filtered,20,slope,20);
    assert(z.q==1); checks=checks+1;
    s.cmd=single(.04); s.q=1;
    s.filtered=(single(2.75)*single(.31)-s.cmd)/single(.25);
    [z,~]=step(s,0,-.31,s.filtered,20,slope,20);
    assert(z.q==1); checks=checks+1;
    % Constant positive/negative error, reversal, subthreshold noise.
    tt=(0:20:4000)'; yy=-4*ones(size(tt)); yy(tt>=2000)=4;
    cases={yy,zeros(size(tt)); -10*ones(size(tt)),zeros(size(tt)); ...
        .29*sin(tt),.29*cos(tt)};
    for c=1:size(cases,1)
        trace=run_trace(tt,cases{c,1},cases{c,2},slope,20);
        assert(all(abs(trace(:,5))<=20.00001)); checks=checks+1;
        assert(all(abs(diff([0;trace(:,4)]))<=slope*.02+1e-5)); checks=checks+1;
        if c==3, assert(all(trace(:,4:5)==0,'all')); checks=checks+1; end
        if c==2, assert(abs(trace(end,4)-20)<1e-5); checks=checks+1; end
        traces(end+1).name=sprintf('synthetic_%d_slew_%d',c,slope);
        traces(end).columns='ms,yaw_deg,rate_dps,internal_rpm,quantized_rpm,desired_rpm,filtered_rate_dps';
        traces(end).samples=trace;
    end
    % Historical HWT source times are already relative to first actual TX.
    % Latest rate source <= HWT time only; never interpolate future frames.
    for k=1:numel(data.runs)
        run=data.runs(k); h=run.heading_samples; r=run.rate_samples;
        ht=[h.ms]'; rt=[r.ms]'; assert(all(diff(ht)>0)&&all(diff(rt)>0));
        checks=checks+1;
        for bracketChoice=1:3
        batches=run.batches; times=zeros(numel(batches),1); base=zeros(numel(batches),4);
        for b=1:numel(batches)
            bracket=batches(b).decision_time_bracket_ms;
            times(b)=bracket(1)+(bracketChoice-1)*(bracket(2)-bracket(1))/2;
            base(b,:)=batches(b).base_rpm;
        end
        % Product ticks are integer milliseconds; midpoint rounded downward.
        times=floor(times); yaw=zeros(size(times)); rate=yaw; rateTime=yaw; yawTime=yaw;
        for j=1:numel(times)
            ix=find(rt<=times(j),1,'last'); assert(~isempty(ix));
            rate(j)=r(ix).rate_dps; rateTime(j)=rt(ix);
            ih=find(ht<=times(j),1,'last'); assert(~isempty(ih));
            yaw(j)=h(ih).yaw_relative_deg; yawTime(j)=ht(ih);
        end
        assert(all(rateTime<=times) && all(yawTime<=times)); checks=checks+1;
        tr=run_trace(times,yaw,rate,slope,20);
        assert(all(abs(tr(:,5))<=20.00001)); checks=checks+1;
        elapsed=[20;diff(times)];
        assert(all(abs(diff([0;tr(:,4)]))<=slope*elapsed/1000+1e-5)); checks=checks+1;
        cap=min(20,min(base,[],2)); mixedCorrection=max(-cap,min(cap,tr(:,5)));
        trim=fix(mixedCorrection+sign(mixedCorrection)*.5);
        wheels=base+trim*[-1 1 -1 1];
        assert(all(wheels>=0,'all') && all(abs(trim)<=cap)); checks=checks+1;
        assert(all(trim(cap==0)==0)); checks=checks+1;
        ix=numel(summaries)+1;
        summaries(ix).input=run.input; summaries(ix).slew_rpm_s=slope;
        summaries(ix).decision_bracket_choice=bracketChoice;
        summaries(ix).samples=numel(times); summaries(ix).max_rate_age_ms=max(times-rateTime);
        summaries(ix).max_abs_internal_rpm=max(abs(tr(:,4)));
        summaries(ix).max_abs_output_rpm=max(abs(tr(:,5)));
        summaries(ix).mean_abs_desired_gap_rpm=mean(abs(tr(:,6)-tr(:,4)));
        summaries(ix).slew_bound_samples=sum(abs(diff([0;tr(:,4)]))>=slope*elapsed/1000-1e-5);
        summaries(ix).wheel_cap_clipped_batches=sum(abs(tr(:,5))>cap);
        summaries(ix).max_abs_integer_trim_rpm=max(abs(trim));
        traces(end+1).name=sprintf('%s_slew_%d_bracket_%d',run.input,slope,bracketChoice);
        traces(end).columns='ms,yaw_deg,rate_dps,internal_rpm,quantized_rpm,desired_rpm,filtered_rate_dps';
        traces(end).samples=tr; traces(end).rate_source_ms=rateTime;
        traces(end).yaw_source_ms=yawTime; traces(end).wheel_cap=cap;
        traces(end).integer_trim=trim; traces(end).mixed_unsigned_wheel_rpm=wheels;
        end
    end
end
result.kind='Fixed measured/synthetic input command shadow; NOT closed-loop or vehicle performance prediction';
result.matlab_version=version; result.checks_passed=checks;
result.kp=2.75; result.kd=.25; result.rate_filter_tau_ms=80;
result.slew_candidates_rpm_s=slopes; result.limit_rpm=20;
result.input_sha256=sha(input); result.source_sha256=sha(source);
result.model_sha256=sha([mfilename('fullpath') '.m']);
result.time_policy='Each run own relative time; 25 batch decision brackets early/mid/late integer-ms ticks; latest yaw AND rate <= call; first call dt20. Downstream min(20,minbase), original integer rounding and wheel sign mix. No motor/plant model.';
result.float_policy='single arithmetic models C float; unsigned elapsed via mod 2^32; quantizer integer, truncation toward zero';
result.checked_R={'RUN-01','RUN-04','RUN-07','FIELD-06','PWR-01'};
result.checked_E={'LOC-02','LOC-07','MOT-02','MOT-04','RUN-06','CAL-02'};
result.open_Q={'FIELD-05','OBS-03','QR-04: pending official clarification'};
result.summaries=summaries;
writejson(fullfile(out,'result.json'),result);
writejson(fullfile(out,'traces.json'),traces);
fprintf('PASS %d assertions; input=%s; source=%s\n',checks,result.input_sha256,result.source_sha256);
for k=1:numel(summaries)
    x=summaries(k); fprintf('%s slew=%d bracket=%d max=%.2f gap=%.3f bound=%d age=%.0fms cap=%d\n',x.input,x.slew_rpm_s,x.decision_bracket_choice,x.max_abs_output_rpm,x.mean_abs_desired_gap_rpm,x.slew_bound_samples,x.max_rate_age_ms,x.wheel_cap_clipped_batches);
end
end

function s=fresh
s=struct('initialized',false,'tick',0,'filtered',single(0),'cmd',single(0),'q',0);
end

function [s,ok,correction,desired,elapsed]=step(s,target,yaw,rate,now,slope,limit)
% Mirror CHASSIS/USER/heading_controller.c HoldStepRoute; only slope varies.
ok=false; correction=single(0); desired=single(NaN); elapsed=0;
target=single(target); yaw=single(yaw); rate=single(rate); limit=single(limit);
if any(~isfinite([target yaw rate limit])) || abs(target)>180 || abs(yaw)>180 || abs(rate)>2000 || limit<=0 || limit>20, return; end
err=target-yaw;
while err>=single(180), err=err-single(360); end
while err<single(-180), err=err+single(360); end
if abs(err)>10, return; end
if s.initialized, elapsed=mod(now-s.tick,2^32); else, elapsed=20; end
if elapsed>=100, return; end
if s.initialized && elapsed==0, correction=single(s.q)*single(.1); ok=true; return; end
dt=single(elapsed);
if s.initialized, filtered=s.filtered+(dt/(single(80)+dt))*(rate-s.filtered); else, filtered=rate; end
desired=single(2.75)*err-single(.25)*filtered;
if abs(err)<=single(.3) && abs(filtered)<=single(.3), desired=single(0); end
desired=max(-limit,min(limit,desired));
cap=single(slope/1000)*dt;
s.cmd=s.cmd+max(-cap,min(cap,desired-s.cmd));
for j=1:40
    delta=s.cmd*single(10)-single(s.q);
    if delta>single(.65), s.q=s.q+1;
    elseif delta<single(-.65), s.q=s.q-1;
    else, break; end
end
s.q=max(-fix(double(limit*10)),min(fix(double(limit*10)),s.q));
s.filtered=filtered; s.tick=now; s.initialized=true;
correction=single(s.q)*single(.1); ok=true;
end

function tr=run_trace(t,y,r,slope,limit)
s=fresh; tr=zeros(numel(t),7);
for j=1:numel(t)
    [s,ok,q,d]=step(s,0,y(j),r(j),mod(t(j),2^32),slope,limit);
    assert(ok,'Unexpected rejected fixed-input frame');
    tr(j,:)=[t(j),y(j),r(j),double(s.cmd),double(q),double(d),double(s.filtered)];
end
end

function h=sha(path)
fid=fopen(path,'rb'); bytes=fread(fid,Inf,'*uint8'); fclose(fid);
md=java.security.MessageDigest.getInstance('SHA-256'); md.update(bytes);
h=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2)',1,[]));
end

function writejson(path,obj)
fid=fopen(path,'w','n','UTF-8'); fprintf(fid,'%s\n',jsonencode(obj)); fclose(fid);
end
