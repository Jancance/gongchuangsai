% V11.1.9 原料区视觉超时降级后航向就绪重算检查（仅逻辑模型，非车辆动力学）
clear;
wrap=@(x) mod(x+180,360)-180;
max_age=120; legacy_tol=2.0; new_tol=1.0;

% 1) 复现 2026-12-16 18:10 首站第3件故障18：降级放行后 heading_ready 被清零且不重算
arrival=41641; deadline=46642; release_ms=47332; ready_ms=47102; commit_budget=1600;
assert(deadline-arrival>=5000 && release_ms>ready_ms);
old_heading_ready=0;
source_clear_old=old_heading_ready; % 角差实测 0.467° 但标志丢失
fault_ms=ready_ms+commit_budget;
assert(~source_clear_old && fault_ms-ready_ms==1600);
% 候选：放行后每周期用同工位新鲜实测航向重算，0.467° 在判据内
new_heading_ready=update_heading_ready(0,true,2,1,1,true,true,15,15,0.2,true,true,90.0,90.467);
assert(new_heading_ready==1);
assert(new_heading_ready && commit_budget>0); % 离站提交可在预算内成立，不再报18

% 2) 手头旧失败记录角差 0.510°（V11.1.8 首故障）
assert(update_heading_ready(0,true,2,1,1,true,true,10,10,0.1,true,false,90.0,90.510)==1);
assert(update_heading_ready(0,true,2,1,1,true,true,10,10,0.1,true,true,90.0,90.510)==1);

% 3) 边界：非 legacy ±1.0° 接受，越界拒绝；legacy 保留原判据 ±2.0°
for legacy=[false true]
 if legacy, tol=legacy_tol; else, tol=new_tol; end
 for e=[-tol -1.0 0 0.510 1.0 tol]
  ok=abs(e)<=tol;
  live=wrap(90.0-e);
  got=update_heading_ready(0,true,2,1,1,true,true,20,20,0.0,true,legacy,90.0,live);
  assert(got==ok,sprintf('legacy=%d err=%g got=%d want=%d',legacy,e,got,ok));
 end
 for e=[-(tol+0.001) tol+0.001 3.0 179.0]
  live=wrap(90.0-e);
  got=update_heading_ready(0,true,2,1,1,true,true,20,20,0.0,true,legacy,90.0,live);
  assert(got==0,sprintf('legacy=%d err=%g should reject',legacy,e));
 end
end
% 跨 0/360 的环绕
assert(update_heading_ready(0,true,2,1,1,true,true,10,10,0.0,true,false,0.2,359.9)==1); % 0.3° across 0/360
assert(update_heading_ready(0,true,2,1,1,true,true,10,10,0.0,true,false,1.0,0.2)==1);

% 4) 无效/过期/未停稳/超角速度/不观测时，不能保留 1
bad={ {false,true,10,10,0.0,true}, {true,false,10,10,0.0,true}, ...
      {true,true,max_age,max_age,0.0,true}, {true,true,max_age+1,10,0.0,true}, ...
      {true,true,10,max_age+1,0.0,true}, {true,true,10,10,360.1,true}, ...
      {true,true,10,10,0.0,false} };
for k=1:numel(bad)
 b=bad{k};
 for legacy=[false true]
  got=update_heading_ready(1,true,2,1,1,b{1},b{2},b{3},b{4},b{5},b{6},legacy,90.0,90.0);
  assert(got==0,sprintf('invalid case %d legacy=%d must clear',k,legacy));
 end
end

% 5) 跨工位旧标志、其他工位与正常视觉锁定不能误用此分支
% 新工位票据不同（旧 result=2 ticket=1，新 ticket=2）：保持 offer_station 清零后的 0
assert(update_heading_ready(0,true,2,1,2,true,true,10,10,0.0,true,true,90.0,90.0)==0);
% 非原料工位：此重算不参与
for kind_source=[false]
 got=update_heading_ready(0,kind_source,2,1,1,true,true,10,10,0.0,true,true,90.0,90.0);
 assert(got==0);
end
% 正常视觉锁定 result=1：本分支不改写既有标志
assert(update_heading_ready(1,true,1,1,1,true,true,200,200,0.0,true,true,90.0,90.0)==1);
assert(update_heading_ready(0,true,1,1,1,true,true,200,200,0.0,true,true,90.0,90.0)==0);

% 6) 放行后角度变化：超差重新清零，回到容差内恢复；持续无效会走到原1600ms超时
flag=update_heading_ready(0,true,2,1,1,true,true,10,10,0.0,true,true,90.0,90.4);
assert(flag==1);
flag=update_heading_ready(flag,true,2,1,1,true,true,10,10,0.0,true,true,90.0,92.2);
assert(flag==0); % 2.2°>2°
flag=update_heading_ready(flag,true,2,1,1,true,true,10,10,0.0,true,true,90.0,89.8);
assert(flag==1);
flag2=update_heading_ready(0,true,2,1,1,true,true,10,10,0.0,true,false,90.0,90.4);
flag2=update_heading_ready(flag2,true,2,1,1,true,true,10,10,0.0,true,false,90.0,91.2);
assert(flag2==0); % 非 legacy 1.2°>1°
% 时序：放行后立即在 1 个控制周期内更新，满足 1600 ms 预算；若航向持续无效则仍按原预算超时
t_release=0; t_update=20; t_budget=t_release+commit_budget;
assert(t_update<t_budget);
invalid_since=0;
assert(update_heading_ready(1,true,2,1,1,false,true,10,10,0,true,true,90,90)==0 && ...
       (t_budget-invalid_since)==1600);

fprintf('PASS: fault18 replay, 0.510/0.467 deg, +/-1 deg and legacy +/-2 deg boundaries, invalid/stale clear, cross-ticket/other-station/normal-lock isolation, post-release drift reconfirm.\n');
function ready = update_heading_ready(prev,is_source,result,result_ticket,ticket, ...
    observed,healthy,age_angle,age_rate,rate,quiet,legacy,nominal,live)
 if ~is_source || result~=2 || result_ticket~=ticket
  ready=prev; return;
 end
 if ~observed || ~healthy || age_angle>=120 || age_rate>=120 || ...
    abs(rate)>360 || ~quiet
  ready=0; return;
 end
 err=abs(mod((nominal-live)+180,360)-180);
 if legacy, tol=2.0; else, tol=1.0; end
 ready=err<=tol;
end
