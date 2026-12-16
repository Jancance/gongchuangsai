% V11.1.12 MATLAB 前置检查：HWT101 0x48 按官方协议完整流程
% KEY解锁(FF AA 69 88 B5, 200ms) -> 48 01 -> 500ms -> 保存(FF AA 00 00 00)
% -> 等20s -> 回读 27 48 -> 55 5F 00 表示成功；非0或超时判失败。
clear; clc;

cmd = [0xFF 0xAA 0x69 0x88 0xB5; ...
       0xFF 0xAA 0x48 0x01 0x00; ...
       0xFF 0xAA 0x00 0x00 0x00; ...
       0xFF 0xAA 0x27 0x48 0x00];
assert(isequal(cmd(1,:),[255 170 105 136 181]));
assert(isequal(cmd(2,:),[255 170 72 1 0]));
assert(isequal(cmd(3,:),[255 170 0 0 0]));
assert(isequal(cmd(4,:),[255 170 39 72 0]));

% 1) 正常成功：data0=0 -> 55 5F 00 成功
r=sim_cal48(0,true); % data0=0, has_reply=true
assert(r.result==1 && r.state==8 && r.start_tx==1 && r.end_tx==1);
assert(r.reply_bytes(1)==0x55 && r.reply_bytes(2)==0x5F && r.reply_bytes(3)==0x00);
assert(r.sent_time(1)<=10); % unlock at start
assert(r.sent_time(2)>=200); % after 200ms
assert(r.sent_time(3)>=r.sent_time(2)+500); % after 500ms
assert(r.read_time>=r.sent_time(3)+20000); % 20s acquisition
assert(r.finish_time < 21000);
fprintf('case1 success PASS finish=%.1fms\n',r.finish_time);

% 2) 状态非0 -> 失败 cause13
r=sim_cal48(1,true);
assert(r.result==2 && r.state==9 && r.cause==13);
fprintf('case2 status non-zero fail PASS\n');

% 3) 无回读回复 -> 超时失败 cause14
r=sim_cal48(0,false,false);
assert(r.result==2 && r.state==9 && r.cause==14);
fprintf('case3 readback timeout fail PASS\n');

% 4) BootReady 接收条件：result1/state8/mode2/start_tx1/end_tx1
r=sim_cal48(0,true);
ok = r.result==1 && r.state==8 && r.start_tx==1 && r.end_tx==1;
assert(ok);
fprintf('preflight_cal48_official PASS\n');

function r=sim_cal48(status_byte,has_reply,reply)
if nargin<3, reply=true; end
r=struct('result',0,'state',0,'cause',0,'start_tx',0,'end_tx',0, ...
    'reply_bytes',zeros(1,11),'sent_time',[0 0 0 0],'read_time',0,'finish_time',0);
% 简化状态推进：tx 完成延迟10ms
t=0; phase=0; tick=0;
while t<30000
  t=t+10;
  switch phase
    case 0
      r.sent_time(1)=t; phase=1; tick=t; % unlock sent
    case 1
      if t-tick>=10, phase=2; tick=t; end % tx done -> 200ms wait
    case 2
      if t-tick>=200, r.sent_time(2)=t; phase=3; tick=t; end % 48 01 sent
    case 3
      if t-tick>=10, r.start_tx=1; phase=4; tick=t; end
    case 4
      if t-tick>=500, r.sent_time(3)=t; phase=5; tick=t; end % save sent
    case 5
      if t-tick>=10, phase=6; tick=t; end
    case 6
      if t-tick>=20000, r.sent_time(4)=t; r.read_time=t; phase=7; tick=t; end
    case 7
      if t-tick>=10, phase=8; end % read cmd tx done
    case 8
      if has_reply && t-tick>=100
        if status_byte==0
          r.reply_bytes(1:3)=[0x55 0x5F 0x00];
          r.result=1; r.state=8; r.end_tx=1;
        else
          r.reply_bytes(1:3)=[0x55 0x5F status_byte];
          r.result=2; r.state=9; r.cause=13;
        end
        r.finish_time=t; return;
      elseif ~has_reply && t-tick>=1200
        r.result=2; r.state=9; r.cause=14; r.finish_time=t; return;
      end
  end
end
end
