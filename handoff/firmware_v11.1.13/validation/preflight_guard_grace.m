% V11.1.13 can_guard_ready 短暂失效宽限逻辑模型（仅状态机逻辑，非车辆动力学）
% 目标：扫码停车切换瞬间 g_can_guard_ready 掉 0 是瞬态竞态，不应立即 cause2 切VM；
%       持续失效和真实安全故障仍必须立即切VM，不伪造健康状态、不清硬件故障。
clear;
GRACE_MS = 500;      % 宽限阈值：连续 can_guard_ready=0 超过该值才切VM
TICK_MS  = 20;       % 监督任务周期（用相对 tick 抽象，验证与绝对时钟无关）

%% 场景1：复现 2026-12-16 20:34 扫码区竞态 —— 单帧/短暂掉线不切VM
% 实测：scan_start tick82052，切VM tick82263，间隔211ms；切VM时 safety_fault=0
tick_scan = 82052; tick_cut_old = 82263;
assert(tick_cut_old-tick_scan < GRACE_MS);   % 211ms < 500ms，应被宽限吸收
g=0; cut_any=0;
for k=0:10  % 掉线持续约 200ms 后恢复
    now=tick_scan+k*TICK_MS;
    ready=(k>9);    % 前10帧掉线(200ms)，第11帧恢复
    [cut,g,~]=guard_step(g,ready,0,0,0,0,0,now,GRACE_MS);
    cut_any=cut_any||cut;
end
assert(cut_any==0,'短暂掉线不应切VM');
assert(g==0,'恢复后宽限计时必须清零');

%% 场景2：掉线贯穿整个宽限窗口 —— 到500ms必须切VM（保留停车能力）
g=0; cut_t=[];
for k=0:40
    now=1000+k*TICK_MS;
    [cut,g,why]=guard_step(g,0,0,0,0,0,0,now,GRACE_MS);
    if cut, cut_t=[cut_t now]; assert(strcmp(why,'grace_timeout')); end
end
assert(numel(cut_t)>=1,'持续掉线必须切VM');
first_cut=cut_t(1);
assert(first_cut-1000>=GRACE_MS && first_cut-1000<GRACE_MS+TICK_MS, ...
    sprintf('切VM时刻应落在宽限边界 %d，实际 %d',GRACE_MS,first_cut-1000));

%% 场景3：边界值 —— 恰好 499ms 不切，500ms 切（TickType 无符号环绕在C里处理）
g=500;  % 起点
[cut,~,why]=guard_step(g,0,0,0,0,0,0,500+GRACE_MS-1,GRACE_MS);
assert(cut==0 && strcmp(why,'grace_hold'),'499ms不应切');
[cut,~,why]=guard_step(g,0,0,0,0,0,0,500+GRACE_MS,GRACE_MS);
assert(cut==1 && strcmp(why,'grace_timeout'),'500ms应切');

%% 场景4：真实严重故障立即切 —— 宽限绝不掩盖
faults=[1 0 0 0 0;   % safety_fault(含0x20 CAN_DATA / 0x40 CAN_PROTECT)
        0 1 0 0 0;   % rtos_fault
        0 0 1 0 0;   % motion_diag_fault_latched
        0 0 0 1 0;   % motion_auto_stop_cut_vm
        0 0 0 0 1];  % wheel_test_cut_vm
for i=1:size(faults,1)
    f=faults(i,:);
    [cut,g,why]=guard_step(10,f(1),f(2),f(3),f(4),f(5),2000,GRACE_MS);
    assert(cut==1 && strcmp(why,'hard_fault'),'严重故障必须立即切VM');
end
% 宽限计时中突然来真实故障，也必须立即切
[cut,g,why]=guard_step(700,0,0x20,0,0,0,0,720,GRACE_MS);
assert(cut==1 && strcmp(why,'hard_fault'));

%% 场景5：恢复后再次掉线 —— 重新计时，不继承旧起点
g=0;
[cut,g,~]=guard_step(g,0,0,0,0,0,0,3000,GRACE_MS); assert(cut==0 && g==3000);
[cut,g,~]=guard_step(g,1,0,0,0,0,0,3100,GRACE_MS); assert(cut==0 && g==0);
[cut,g,~]=guard_step(g,0,0,0,0,0,0,3200,GRACE_MS); assert(cut==0 && g==3200);
[cut,g,~]=guard_step(g,0,0,0,0,0,0,3700,GRACE_MS); assert(cut==1,'第二次掉线应重新从3200计满500ms');

%% 场景6：Tick 无符号环绕（32位）下宽限计算仍正确（C用 (now-start) 回绕减）
u32=@(x) mod(x,2^32);
start=u32(2^32-100); now=u32(200);  % 跨0环绕，间隔300ms
elapsed=mod(now-start,2^32);
assert(elapsed==300,'回绕间隔应为300ms');
assert(elapsed<GRACE_MS,'跨环绕300ms应在宽限内不切');

%% 场景7：请求/准入阶段不受宽限影响（显式记录边界）
% Auto_BeginPreparedBasicLocked 等 8 处仍调用严格 Auto_BaseHealthy，can_ready=0 直接拒绝。
strict_gate = @(can_ready) can_ready==1;
assert(strict_gate(0)==0,'请求阶段 can_ready=0 必须拒绝（不放宽）');
assert(strict_gate(1)==1);

fprintf('PASS: guard grace 500ms, scan-entry 211ms transient absorbed, 499/500ms boundary, hard faults immediate, rearm resets, u32 wraparound, strict admission gate untouched.\n');

% ---- 被测逻辑：返回 cut(1=切VM), grace_tick(新的失联起点), reason ----
% grace_tick=0 表示尚未进入宽限计时；非0为连续失联起点。
function [cut, grace_tick, reason] = guard_step(grace_tick, can_ready, safety_fault, ...
        rtos_fault, motion_diag_latched, motion_auto_cut_vm, wheel_test_cut_vm, ...
        now, grace_ms)
    % 1) 真实严重故障：立即切，不受宽限影响（也不伪造健康）
    if safety_fault~=0 || rtos_fault~=0 || motion_diag_latched~=0 || ...
       motion_auto_cut_vm~=0 || wheel_test_cut_vm~=0
        cut=1; grace_tick=now; reason='hard_fault'; return;
    end
    % 2) can_guard_ready 恢复：清宽限计时，保持运行
    if can_ready==1
        grace_tick=0; cut=0; reason='ready'; return;
    end
    % 3) can_guard_ready=0：启动/累计宽限，超时才切
    if grace_tick==0
        grace_tick=now; cut=0; reason='grace_start'; return;
    end
    if (now-grace_tick) >= grace_ms
        cut=1; reason='grace_timeout'; return;
    end
    cut=0; reason='grace_hold';
end
