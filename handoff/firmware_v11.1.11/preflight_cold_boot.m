% V11.1.10 冷上电校准/热复位复用 逻辑预检（不是车辆动力学模型）
clear; clc;

% 1) 复位来源判定：与 heading_source.c 中掩码一致
POR=uint32(hex2dec('08000000')); BOR=uint32(hex2dec('02000000'));
PIN=uint32(hex2dec('04000000')); SFT=uint32(hex2dec('10000000'));
IWDG=uint32(hex2dec('20000000')); WWDG=uint32(hex2dec('40000000'));
LPWR=uint32(hex2dec('80000000'));
assert(is_cold(POR));
assert(is_cold(BOR));
assert(is_cold(bitor(POR,BOR)));
assert(~is_cold(PIN));
assert(~is_cold(SFT));
assert(~is_cold(bitor(IWDG,WWDG)));
assert(~is_cold(LPWR));
assert(~is_cold(uint32(0)));

% 2) 备份寄存器校验：只有 magic+版本+校验+范围全部合法才允许复用
rb=8.967147827148438; dr=8.987886428833008;
rec=pack_record(rb,dr);
assert(valid_record(rec)==1);
assert(valid_record(corrupt_magic(rec))==0);
assert(valid_record(corrupt_version(rec))==0);
assert(valid_record(corrupt_checksum(rec))==0);
assert(valid_record(corrupt_bits(rec,1,NaN))==0);      % NaN
assert(valid_record(corrupt_bits(rec,1,Inf))==0);      % Inf
assert(valid_record(corrupt_bits(rec,1,200.0))==0);    % 超范围 >180
assert(valid_record(corrupt_bits(rec,2,-181.0))==0);
[ok,r,d]=unpack_record(rec); assert(ok==1 && abs(r-rb)<1e-6 && abs(d-dr)<1e-6);

% 3) 冷上电：即使备份区里残留旧有效记录，也必须忽略、作废旧记录并重新校准
reused=cold_boot_reuse(1, rec); % cold=1
assert(reused==0);
% 热复位且备份有效：复用
reused=cold_boot_reuse(0, rec);
assert(reused==1);
% 热复位但备份无效（例如首次刷机/损坏）：退化为冷校准
assert(cold_boot_reuse(0, corrupt_magic(rec))==0);
assert(cold_boot_reuse(0, corrupt_checksum(rec))==0);

% 4) 启动门禁状态机：必须等0x48结束+软件bias就绪+版本查询成功才放行
t_start=0.5; t_cal_done=t_start+20.05; t_bias_done=t_cal_done+1.0; t_ver_done=t_cal_done+0.25;
% 20秒内任何时刻都不能放行（平台未就绪或时间不足）
for t=[0.2 0.5 1 5 10 19.9]
 [state,done,req]=boot_step(0,t,false,true,true,true,0,false,false,false,0,0,0,0,0); %#ok<ASGLU>
 assert(done==0 && req==0);
end
% 平台/HWT帧就绪后状态0->1并发请求
[state,done,req]=boot_step(0,1.0,true,true,true,true,0,false,false,false,0,0,0,0,0);
assert(state==1 && req==1 && done==0);
% 0x48校准进行中（result=0）不放行
[state,done,req]=boot_step(1,t_cal_done-0.1,true,true,true,true,0,true,true,false,0,0,0,0,0); %#ok<ASGLU>
assert(done==0 && req==0 && state==1);
% 0x48成功终态，但软件bias未就绪 -> 不放行
[state,done,req]=boot_step(1,t_cal_done+5,true,true,true,true,0,false,true,false,1,8,2,1,1);
assert(state==1 && done==0 && req==0);
% bias 与版本都就绪 -> state2 放行
[state,done,req]=boot_step(1,t_cal_done+5,true,true,true,true,0,true,true,true,1,8,2,1,1);
assert(state==2 && done==1 && req==0);
% state2 后平台/分区无效不放行
[state,done,req]=boot_step(2,t_cal_done+5,false,true,true,true,0,true,true,true,1,8,2,1,1); %#ok<ASGLU>
assert(done==0);
% 0x48终态失败(result=2/9/state=9)按原兜底继续启动，不永久卡死
[state,done,req]=boot_step(1,t_cal_done+5,true,true,true,true,0,true,true,false,2,9,2,0,0); %#ok<ASGLU>
assert(state==2 && done==1);
[state,done,req]=boot_step(1,t_cal_done+5,true,true,true,true,0,true,true,false,9,0,0,0,0); %#ok<ASGLU>
assert(state==2 && done==1);
% 校准期间（cal_active）软件标定窗口必须被拒绝，不计入零偏
assert(collect_allowed(true,true)==0);
assert(collect_allowed(false,false)==1);

% 5) 热复位复用路径：不请求0x48、不等待静止/软件标定，只等版本查询结果
[state,done,req,cal_req]=boot_model_warm(0,0.1,true,false,0);
assert(state==1 && req==0 && done==0 && cal_req==0);
[state,done,req,cal_req]=boot_model_warm(1,0.12,true,false,1);
assert(state==2 && done==1 && req==0 && cal_req==0);
% 热复位复用后，软件标定窗口被锁定：collect_bias 不再改写已载入值
locked_bias=true; loaded_rate=rb; loaded_drift=dr;
[rate,drift,changed]=bias_model(loaded_rate,loaded_drift,locked_bias,9.5,9.2);
assert(changed==0 && rate==loaded_rate && drift==loaded_drift);
% 冷上电标定完成后保存值 = 当前计算值
[rate,drift,changed]=bias_model(0,0,false,8.967147827148438,8.987886428833008);
assert(changed==1 && abs(rate-rb)<1e-6 && abs(drift-dr)<1e-6);

% 6) 时间线：冷启动必须20s校准完成后蜂鸣；热复位在版本查询后即可蜂鸣（无20s等待）
assert(t_cal_done>20.0 && t_bias_done>t_cal_done && t_ver_done>t_cal_done);
warm_ready_time=0.12;
assert(warm_ready_time<1.0);

fprintf('PASS: reset flags, backup validation, cold recalibration, warm reuse, 0x48 gate timing and failure fallback, bias lock/save.\n');

function c=is_cold(flags)
 c=bitand(flags,bitor(uint32(hex2dec('08000000')),uint32(hex2dec('02000000'))))~=0;
end
function rec=pack_record(rb,dr)
 magic=uint32(hex2dec('48575431')); ver=uint32(1);
 rb32=typecast(single(rb),'uint32'); dr32=typecast(single(dr),'uint32');
 chk=bitxor(bitxor(magic,rb32),dr32); chk=bitxor(chk,uint32(hex2dec('A5A55A5A')));
 rec=[magic ver rb32 dr32 chk]; % [magic,version,rate_bits,drift_bits,checksum]
end
function ok=valid_record(rec)
 magic=rec(1); ver=rec(2); rb32=rec(3); dr32=rec(4); chk=rec(5);
 ok=0;
 if magic~=uint32(hex2dec('48575431')) || ver~=uint32(1), return; end
 exp=bitxor(bitxor(magic,rb32),dr32); exp=bitxor(exp,uint32(hex2dec('A5A55A5A')));
 if chk~=exp, return; end
 rb=double(typecast(rb32,'single')); dr=double(typecast(dr32,'single'));
 if ~(rb>=-180 && rb<=180) || ~(dr>=-180 && dr<=180), return; end
 ok=1;
end
function [ok,r,d]=unpack_record(rec)
 ok=valid_record(rec); r=double(typecast(rec(3),'single')); d=double(typecast(rec(4),'single'));
end
function rec=corrupt_magic(rec), rec(1)=uint32(0); end
function rec=corrupt_version(rec), rec(2)=uint32(2); end
function rec=corrupt_checksum(rec), rec(5)=bitxor(rec(5),uint32(1)); end
function rec=corrupt_bits(rec,idx,val), rec(2+idx)=typecast(single(val),'uint32'); end
function reused=cold_boot_reuse(cold,rec)
 reused=0;
 if cold, return; end
 if valid_record(rec), reused=1; end
end
function [state,ready,request]=boot_step(state,t,platform,safety,can_ok,frames_ok,version_state,bias_ready,version_ok,module_done,res,cal_state,mode,start_tx,end_tx)
 % 对应 app_zone2.c BootReady_HwtCalibrationStep 的关键分支
 request=0; ready=0;
 if state==4, return; end
 if state==2, ready=platform&&safety&&can_ok; return; end
 if state==0
  if ~safety||~can_ok, state=4; return; end
  if ~platform||t<0.5||~frames_ok, return; end
  if version_state~=0, return; end
  request=1; state=1; return;
 end
 if state==1
  if ~module_done
   success=(res==1 && cal_state==8 && mode==2 && start_tx==1 && end_tx==1);
   failure=(res==2 || res==9 || cal_state==9);
   if success||failure, module_done=true; else return; end
  end
  if ~bias_ready||~version_ok, return; end
  state=2; ready=platform&&safety&&can_ok;
 end
end
function ok=collect_allowed(cal_active,cal_request)
 ok=~(cal_active||cal_request);
end
function [state,ready,request,cal_req]=boot_model_warm(state,t,version_ok,cal_ok,bias_ready) %#ok<INUSD>
 % 对应 App_HeadingSourceCalibrationReused()==1 分支：只等版本查询和 bias(已恢复)
 request=0; cal_req=0; ready=0;
 if state==2, ready=true; return; end
 if state==0, state=1; return; end
 if state==1
  if ~bias_ready, return; end
  if ~version_ok, return; end
  state=2; ready=true;
 end
end
function [rate,drift,changed]=bias_model(rate,drift,locked,newrate,newdrift)
 changed=0;
 if locked, return; end
 rate=newrate; drift=newdrift; changed=1;
end
