% Historical-trajectory shadow; no claim of improved closed-loop time.
folder=fileparts(mfilename('fullpath')); repo=fileparts(fileparts(folder));
logs={fullfile(repo,'_speed_upgrade_work_20261125','turn_cw_live_20261127','run_20261127_135405_666908.jsonl'), ...
 fullfile(repo,'_speed_upgrade_work_20261125','turn_ccw_live_20261127','run_20261127_121216_040763.jsonl')};
source={'3.stm32f407工程/CHASSIS/USER/turn_brake.h', ...
 '3.stm32f407工程/CHASSIS/USER/chassis_kinematics.c', ...
 '3.stm32f407工程/CHASSIS/USER/zdt_emm_config.h'};
for i=1:numel(source), manifest(i)=struct('path',source{i},'sha256',hashfile(fullfile(repo,source{i}))); end
probe=[-.5 -.4 -.3 .3 .4 .5]; raw=floor(abs(single(probe))+single(.5));
assert(isequal(raw,single([1 0 0 0 0 1])));
% LR RR LF RF logical yaw mapping; motor forward bits per current source 0,1,0,1.
wheel_sign=[-1 1 -1 1]; forward_bits=[0 1 0 1];
for cmd=[-.5 .5]
 logical=cmd*wheel_sign; bits=xor(forward_bits,logical<0);
 assert(isequal(bits,ones(1,4)*(cmd>0)));
end
kps=2000:3000; runs=struct([]);
for f=1:numel(logs)
 lines=regexp(fileread(logs{f}),'\r?\n','split'); records=struct([]);
 for n=1:numel(lines)
  if isempty(lines{n}),continue;end
  e=jsondecode(lines{n});
  if strcmp(e.kind,'telemetry')
   if isempty(records),records=e.record;else,records(end+1)=e.record;end %#ok<SAGROW>
  end
 end
 active=records([records.phase]==2 & [records.remote_state]>=2);
 first=find([active.correction_rpm]~=0,1); direction=sign(active(first).correction_rpm);
 % Sampled first request is a profile-start proxy, not captured internal epoch.
 % STOPPING no longer calls TurnBrake: exclude backend STOP/SETTLE/DONE.
 tail=active([active.tick_ms]>=active(first).tick_ms+1625 & ...
     ([active.backend_state]==5 | [active.backend_state]==6));
 remaining=single(direction*[tail.error_mdeg]/1000);
 velocity=single(direction*[tail.rate_mdps]/1000);
 cap=sqrt(single(126.5625)+single(360)*max(single(0),remaining-single(.28)*max(single(0),velocity)))-single(11.25);
 baseline=encode(single(2),remaining,velocity,cap);
 counts=zeros(size(kps)); changed=zeros(size(kps));
 for k=1:numel(kps)
  projected=encode(single(kps(k))/single(1000),remaining,velocity,cap);
  counts(k)=sum(projected==baseline);changed(k)=sum(projected~=baseline);
  assert(all(projected>=0 & projected<=82));
 end
 requested=single([tail.correction_rpm]); projected_actual=floor(abs(requested)+single(.5));
 run=struct('input',logs{f},'input_sha256',hashfile(logs{f}), ...
  'direction',direction,'tail_samples',numel(tail),'tail_first_tick_ms',tail(1).tick_ms, ...
  'kp_milli',kps,'same_raw_samples',counts,'changed_raw_samples',changed, ...
  'requested_nonzero_but_raw_zero_samples',sum(requested~=0 & projected_actual==0), ...
  'baseline_raw_mismatch_vs_logged_request_projection',sum(baseline~=projected_actual), ...
  'tail_ticks_ms',[tail.tick_ms],'remaining_deg',remaining,'velocity_dps',velocity, ...
  'baseline_projected_raw',baseline,'max_kp_projected_raw',encode(single(3),remaining,velocity,cap));
 if isempty(runs),runs=run;else,runs(end+1)=run;end %#ok<SAGROW>
end
result=struct('matlab_version',version,'sources',manifest,'runs',runs, ...
 'probe_requested_rpm',probe,'probe_integer_raw',raw, ...
 'limitations',{{'Historical-trajectory shadow only; no closed-loop time improvement inferred.', ...
 'Current source/config projection, not historical board firmware or actual CAN capture.', ...
 'Sampled error/rate/command are asynchronous; baseline projection need not exactly match requests.', ...
 'Small requests occur inside 0.8deg window; zero encoding alone does not establish slow convergence cause.', ...
 'Profile-tail start inferred from sampled first command plus 1.625s.', ...
 'No D,V,A,J,700ms stable or 1000ms terminal interval changes.'}});
fid=fopen(fullfile(folder,'tail_shadow.json'),'w','n','UTF-8');assert(fid>=0);
fwrite(fid,jsonencode(result),'char');fclose(fid);
fprintf('PASS integer EncodeEmm probes, wheel directions, and 1001 tail Kp shadows per direction.\n');
for f=1:numel(runs),fprintf('run%d tail samples=%d kp3000 changed=%d equivalent=%d\n',f,runs(f).tail_samples,runs(f).changed_raw_samples(end),runs(f).same_raw_samples(end));end
function raw=encode(kp,remaining,velocity,cap)
 goal=min(single(15),kp.*remaining-single(.3).*velocity);
 goal=max(single(0),min(single(90),goal));goal=min(goal,cap);
 rpm=floor(goal/single(6*77/418)*single(10)+single(.000001))*single(.1);
 rpm=min(rpm,single(81.4));raw=floor(abs(rpm)+single(.5));
end
function hex=hashfile(path)
 fid=fopen(path,'rb');assert(fid>=0);data=fread(fid,Inf,'*uint8');fclose(fid);
 md=java.security.MessageDigest.getInstance('SHA-256');md.update(data);
 hex=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
end
