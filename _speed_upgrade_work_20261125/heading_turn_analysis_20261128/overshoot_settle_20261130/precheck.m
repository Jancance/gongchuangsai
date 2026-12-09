% Decision-logic checks for the isolated TURN90PD2 tuning build, not a plant model.
root = fileparts(mfilename('fullpath'));
profile = jsondecode(fileread(fullfile(root,'..','smooth_profile_precheck_20261129','result.json')));
durationMs = 1000 * profile.candidates(2).reference_duration_s;
assert(abs(durationMs - 845.1128) < 0.01);

checks = 1;
for dir = [-1 1]
    [action,~,rpm] = decide(false,dir,dir*91.642,0,1000,10,0,durationMs);
    assert(action==2 && rpm==0);
    [action,stable,rpm] = decide(true,dir,dir*91.642,dir*23.193,1000,10,0,durationMs);
    assert(action==0 && stable==0 && rpm==0);
    checks = checks + 2;

    for angle = [91.642 94 110]
        stable = 0;
        for sample = 1:70
            [action,stable,rpm] = decide(true,dir,dir*angle,0,1000+10*sample,10,stable,durationMs);
            assert(action==double(sample==70) && rpm==0);
            checks = checks + 1;
        end
    end

    [action,stable] = decide(true,dir,dir*91.642,dir*1.1,1000,10,690,durationMs);
    assert(action==0 && stable==0);
    [action,stable,rpm] = decide(true,dir,dir*91.642,0,800,10,690,durationMs);
    assert(action==0 && stable==0 && rpm==0);
    [action,stable,rpm] = decide(true,dir,dir*89.0,0,1000,10,690,durationMs);
    assert(action==0 && stable==0 && dir*rpm>0);
    [action,stable] = decide(true,dir,dir*89.5,0,1000,10,690,durationMs);
    assert(action==1 && stable==700);
    [action,stable] = decide(false,dir,dir*90.9,0,1000,10,690,durationMs);
    assert(action==0 && stable==0);
    checks = checks + 5;

    assert(decide(true,dir,dir*-2.01,0,1000,10,0,durationMs)==2);
    assert(decide(true,dir,dir*91.642,dir*240.1,1000,10,0,durationMs)==2);
    assert(decide(true,dir,dir*91.642,0,1000,100,0,durationMs)==2);
    assert(decide(true,dir,dir*91.642,0,30000,10,0,durationMs)==2);
    assert(decide(true,dir,NaN,0,1000,10,0,durationMs)==2);
    checks = checks + 5;
end

fprintf('PASS: %d checks; profile reference %.3f ms; both directions.\n',checks,durationMs);
fprintf('Measured 1.642 deg overshoot held at zero; stable finish confirms stop only.\n');
fprintf('Existing reverse-angle, rate, update-gap and total-time guards retained.\n');

function [action,stable,rpm] = decide(tune,dir,yaw,rate,t,elapsed,stable,durationMs)
    action = 0;
    rpm = 0;
    observed = dir*yaw;
    remaining = 90-observed;
    if ~(yaw>=-3600 && yaw<=3600 && abs(rate)<=240) || elapsed>=100 || t>=30000 || ...
            observed < -2 || (~tune && observed>91)
        action = 2;
        return;
    end
    if t>=durationMs && abs(rate)<=1 && (abs(remaining)<=0.8 || (tune && remaining<0))
        stable = stable+elapsed;
    else
        stable = 0;
    end
    if stable>=700
        action = 1;
        return;
    end
    available = max(0,remaining-0.28*max(0,dir*rate));
    if t>=durationMs
        goal = max(0,min([15,2.75*remaining,sqrt(2000*available)]));
    else
        goal = sqrt(2000*available);
    end
    rpm = dir*floor(goal/(6*77/418)*10+0.000001)*0.1;
end
