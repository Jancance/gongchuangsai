clear
root=fileparts(mfilename('fullpath'));
track=fullfile(root,'..','20261211-forward-2100-1600-hwt-track');
rpmFile=fullfile(track,'trial_rpm.txt');
base=sscanf(regexprep(fileread(rpmFile),'[{},]',' '),'%f');
base=reshape(base,4,[])';
assert(size(base,1)==30 && all(base(12,:)==397));

% The odometry estimate is calibrated against both completed field runs.
mmPerRpm=pi*77/60;
scale=1.02182540;
runDistance=[2135 2140];
runOdom=[2139 2139];
assert(max(abs(runDistance-runOdom))<=5);

target=2100;
stopAt=2096;
braking=1200;
reserve=.48;
period=.08;
cases=[];
for accel=[1600 2500 4000]
    for decel=[1200 1800 2500]
        for feedbackDelay=[.06 .10 .13 .15]
            for actuatorDelay=[.020 .055]
                [stopped,peak,elapsed,stopCommand,profileFinished]=replay(base,mmPerRpm*scale,stopAt,braking,reserve,period,accel,decel,feedbackDelay,actuatorDelay);
                if ~(profileFinished && stopCommand && stopped>=target-4.1 && stopped<=target+2.0)
                    error('Scenario failed: accel=%g decel=%g feedback=%.3f actuator=%.3f stop=%.2f peak=%.2f elapsed=%.2f.', ...
                        accel,decel,feedbackDelay,actuatorDelay,stopped,peak,elapsed);
                end
                assert(peak/scale<=1601,'Nominal peak exceeded the 1600 mm/s envelope.');
                assert(elapsed<6,'Test exceeded the expected run duration.');
                cases(end+1,:)=[stopped peak elapsed]; %#ok<SAGROW>
            end
        end
    end
end

remaining=[0 10 100 200 400 800 1200 1600 2100];
limit=brakeLimit(remaining,braking,reserve);
assert(limit(1)==0 && all(diff(limit)>=0));
assert(all(limit<=sqrt(2*braking*remaining)+1e-9));
checks=0;
for row=1:12
    for cap=1:397
        wheel=min(base(row,:),cap);
        for trim=[-1 1]*min(20,min(wheel))
            command=wheel+[-1 1 -1 1]*trim;
            for yaw=[-12 0 12]
                offset=round(mean(wheel)*sind(yaw));
                pos=command([1 4]); neg=command([2 3]);
                offset=max(max([-pos neg-417]),min(min([417-pos neg]),offset));
                mixed=command+[1 -1 -1 1]*offset;
                assert(all(mixed>=0 & mixed<=417) && sum(mixed)==sum(wheel));
                checks=checks+1;
            end
        end
    end
end
fprintf('PASS: %d delay/acceleration cases, estimated stop %.2f..%.2f mm, nominal peak <= %.1f mm/s, duration <= %.2f s.\n', ...
    size(cases,1),min(cases(:,1)),max(cases(:,1)),max(cases(:,2))/scale,max(cases(:,3)));
fprintf('Encoder progress uses existing odometry scale %.8f. Two prior field measurements differ from odometry by at most %.1f mm.\n', ...
    scale,max(abs(runDistance-runOdom)));
fprintf('PASS: %d RPM mixing checks preserve mean RPM and [0,417] bounds.\n',checks);
fprintf('Model evidence only. Vehicle stopping distance and calibration require a new measured run.\n');

function out=brakeLimit(remaining,decel,reserve)
    out=max(0,sqrt((decel*reserve).^2+2*decel.*max(0,remaining))-decel*reserve);
end

function [x,peak,endTime,stopCommand,profileFinished]=replay(base,k,stop,decel,reserve,period,accel,plantDecel,feedback,actuator)
    step=.005;
    t=0:step:6;
    x=zeros(size(t));
    speed=0;
    commanded=0;
    applied=0;
    peak=0;
    lastBatch=0;
    riseIndex=1;
    targetTime=0;
    stopTime=inf;
    stopCommand=false;
    profileFinished=false;
    for i=2:numel(t)
        if t(i)+1e-9>=lastBatch+period
            lastBatch=lastBatch+period;
            measuredIndex=max(1,i-round(feedback/step));
            remaining=stop-x(measuredIndex);
            cap=brakeLimit(remaining,decel,reserve);
            if remaining<=0
                commanded=0;
                stopCommand=true;
                stopTime=min(stopTime,t(i)+actuator);
                targetTime=stopTime;
                profileFinished=true;
            else
                rpmLimit=max(4,floor(cap/k));
                commanded=mean(min(base(riseIndex,:),rpmLimit))*k;
                riseIndex=min(12,riseIndex+1);
                targetTime=t(i)+actuator;
            end
        end
        if t(i)>=targetTime, applied=commanded; end
        dv=max(-plantDecel*step,min(accel*step,applied-speed));
        speed=max(0,speed+dv);
        x(i)=x(i-1)+speed*step;
        peak=max(peak,speed);
        if stopCommand && t(i)>=stopTime && speed<=.01
            x=x(i); endTime=t(i); return
        end
    end
    x=x(end); endTime=t(end);
end
