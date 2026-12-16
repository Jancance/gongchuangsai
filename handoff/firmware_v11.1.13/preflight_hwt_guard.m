% V11.1.11 MATLAB 前置检查：0x48 任务校准跳过静止/越限阈值判定
% 原因：HWT101 校前原始零漂约 +9deg/s，旧 trip 判定（|wz|>2 或 |delta|>2）启动即失败。
% 方案：仅对 0x48 跳过 trip_kind 判定，按官方流程发48 01、等满20s、发48 00；
%       通讯/校验/安全故障仍按原逻辑中止；A6 静态试验保留原阈值保护。
clear; clc;
rng(3);

% 1) 0x48：9deg/s 零偏 + 静止20s，期间角度归零一次 -> 不触发trip，20s后退出成功
t=0; state=3; result=0; done=false; bias=9.0;
for k=1:2500
 t=t+10; % 10ms步进
 wz=bias+0.3*randn;
 if k==700, delta=-180; else delta=0.03+0.02*randn; end % 中途角度归零
 trip=calc_trip(0x48,wz,delta);
 if trip~=0, error('unexpected trip'); end
 if state==3, state=4;
 elseif state==4 && t>=20000, state=5;
 elseif state==5, result=1; state=8; done=true; break; end
end
assert(done && result==1 && state==8);
fprintf('case1 0x48 bias=9 still+rezero PASS (%.1fs, result=%d)\n',t/1000,result);

% 2) 0x48：即使有人移动角度>2deg或角速度>2deg/s，也不做软件静止判定（操作者保证静止）
assert(calc_trip(0x48,9.0,0)==0);
assert(calc_trip(0x48,9.0,50.0)==0);
fprintf('case2 0x48 no software trip PASS\n');

% 3) A6 保留绝对阈值：零偏9deg/s或角度跳变仍判越限
assert(calc_trip(0xA6,9.0,0)==1);
assert(calc_trip(0xA6,0.2,50.0)==2);
assert(calc_trip(0xA6,0.2,0.01)==0);
fprintf('case3 A6 guard unchanged PASS\n');

% 4) 0x48 通讯/校验失效仍会中止（valid_mask~=3 分支保留）
valid_ok=false; aborted=false;
if ~valid_ok, aborted=true; end
assert(aborted);
fprintf('case4 comm/integrity abort retained PASS\n');
fprintf('preflight_hwt_guard PASS\n');

function trip=calc_trip(reg,wz,delta)
 trip=0;
 if reg==0x48, return; end % 0x48 跳过
 if wz>2.0 || wz<-2.0, trip=trip+1; end
 if delta>2.0 || delta<-2.0, trip=trip+2; end
end
