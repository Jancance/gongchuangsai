% Fixed-target PD and timing sensitivity. The wheel plant is assumed, not fitted.
here = fileparts(mfilename('fullpath'));
kp = 2.5;
kdValues = [0 0.2 0.3 0.5 0.7 0.85 1];
speedLimit = 140;
riseDps2 = 500;
rpmScale = 6*77/418;
assert(pd_goal(kp,0.3,90,0,speedLimit) == speedLimit);
assert(pd_goal(kp,0.3,20,60,speedLimit) == 32);
assert(pd_goal(kp,0.3,-4,0,speedLimit) == 0);
assert(pd_goal(kp,0.3,0.5,0.3,speedLimit) == 0);
assert(pd_goal(kp,0.3,0.5,10,speedLimit) == 0);
assert(pd_goal(kp,0.3,10,140,speedLimit) == 0);
assert(abs(pd_goal(kp,0.3,27.986,61.584,speedLimit)/rpmScale - 46.586) < 0.01);
assert(pd_goal(kp,0.3,19.913,16.357,speedLimit)/rpmScale < 41);
assert(mod(-170-100+180,360)-180 == 90);
assert(mod(170-(-100)+180,360)-180 == -90);
assert(abs(slew(100,0,0.01,riseDps2)-5)<1e-9);
assert(slew(0,100,0.01,riseDps2)==0);
assert(slew(24,0,0.02,riseDps2)==10);

% Include fast, nominal and slow response and staggered wheel application.
plants = [0.08 1.10 0.00; 0.20 1.00 0.08; 0.40 0.90 0.16];
dts = 0.01;
batch = 7;
motorStagger = 2;
sensorLag = 2;
result = zeros(0,10);
for trialKp = [2 2.25 2.5]
for trialSpeed = [100 120 140]
for kd = kdValues
    for i = 1:size(plants,1)
        for direction = [-1 1]
            tau = plants(i,1); gain = plants(i,2);
            delay = round(plants(i,3)/dts);
            wheel = zeros(1,4);
            yaw = zeros(1401,1);
            rate = yaw;
            commands = yaw;
            current = 0;
            quiet = 0;
            first = NaN;
            for k = 1:1400
                sample = max(1,k-sensorLag);
                remaining = 90 - direction*yaw(sample);
                v = direction*rate(sample);
                goal = pd_goal(trialKp,kd,remaining,v,trialSpeed);
                current = slew(goal,current,dts,riseDps2);
                if mod(k-1,batch)==0
                    applied = floor(10*current/rpmScale+1e-6)/10*rpmScale;
                end
                commands(k) = applied;
                for w = 1:4
                    idx = k-delay-(w-1)*motorStagger;
                    cmd = 0;
                    if idx>0, cmd=commands(idx); end
                    wheel(w) = wheel(w)+(gain*cmd-wheel(w))*dts/(tau+dts);
                end
                rate(k+1) = direction*mean(wheel);
                yaw(k+1) = yaw(k)+dts*rate(k+1);
                if isnan(first) && abs(remaining)<=1 && abs(v)<=3
                    first = (k-1)*dts;
                end
                if (abs(remaining)<=0.8 || remaining<0) && abs(v)<=1
                    quiet = quiet+1;
                else
                    quiet = 0;
                end
                if quiet>=70, break; end
            end
            error = 90-direction*yaw(k+1);
            result(end+1,:) = [trialKp trialSpeed kd i direction first (k-1)*dts error max(abs(rate)) max(0,max(direction*yaw)-90)];
        end
    end
end
end
end
T = array2table(result,'VariableNames',{'P','limit_dps','D','plant','direction','first_target_s','stop_request_s','error_deg','peak_dps','overshoot_deg'});
writetable(T,fullfile(here,'sensitivity.csv'));
candidate = T(T.P==2.25 & T.limit_dps==120 & T.D==1,:);
assert(height(candidate)==6 && all(isfinite(candidate.first_target_s)));
assert(all(abs(candidate.error_deg)<=0.8) && all(candidate.overshoot_deg==0));
assert(all(candidate.stop_request_s<6) && all(candidate.peak_dps<120));
assert(pd_goal(2.25,1,90,0,120)==120);
assert(pd_goal(2.25,1,27.986,61.584,120)/rpmScale<2);
assert(pd_goal(2.25,1,19.913,16.357,120)/rpmScale<26);
disp(candidate);
fprintf('PASS: synthetic parameter comparison and fixed motion command checks.\n');

function goal = pd_goal(kp,kd,remaining,velocity,speedLimit)
    goal = min(speedLimit,max(0,kp*remaining-kd*velocity));
    if remaining<=0.5, goal=0; end
end

function command = slew(goal,previous,dt,riseDps2)
    command = min(goal,previous+riseDps2*dt);
end
