clear
root=fileparts(mfilename('fullpath'));
baseline=fullfile(root,'..','20261211-forward-2100-distance-loop');
source=fileread(fullfile(baseline,'test-project','3.stm32f407工程','CHASSIS','USER','app_speed_trial160.inc'));
rpmTable=regexp(source,'s_trial_rpm\[\]\[4\] = \{([\s\S]*?)\};','tokens','once');
values=sscanf(regexprep(rpmTable{1},'[{},]',' '),'%f');
rise=reshape(values,4,[])';
assert(all(rise(12,:)==397));
gain=0.5;
yawMix=[-1 1 -1 1];
sideMix=[1 -1 -1 1];

% Exercise both directions, slot-dependent wheel headroom and quantization.
checks=0;
for i=1:12
    for cap=[1 4 15 100 278 358 397]
        base=min(rise(i,:),cap);
        for trim=[-1 0 1]*min(20,min(base))
            pre=base+yawMix*trim;
            for err=-10:0.5:10
                nominal=mean(base)*sind(err);
                before=limit(pre,nominal);
                after=limit(pre,gain*nominal);
                wheels=pre+sideMix*after;
                assert(all(wheels>=0 & wheels<=417));
                assert(mean(wheels)==mean(pre) && dot(wheels,yawMix)==dot(pre,yawMix));
                assert(abs(after)<=abs(before) && after*before>=0);
                checks=checks+1;
            end
        end
    end
end
assert(limit(zeros(1,4),0)==0);
fprintf('PASS %d wheel-mixing cases, including zero-speed and both correction signs.\n',checks);

% Use captured HWT relative yaw at the command slot. This holds the
% recorded vehicle motion fixed, so it checks command magnitude only.
stamps={'034450','034839'};
for k=1:numel(stamps)
    log=jsondecode(fileread(fullfile(baseline,['board-20261211-' stamps{k} '-sway-analysis.json'])));
    cmd=log.new.cmd_traces;
    distance=log.new.distance_trace;
    before=[]; after=[]; measured=[];
    for i=1:size(cmd,1)
        if cmd(i,2)==0, continue, end
        cap=distance(distance(:,1)==cmd(i,1),4);
        assert(isscalar(cap));
        base=min(rise(min(i,12),:),cap);
        assert(mean(base)==cmd(i,2));
        trim=cmd(i,3)-dot(base,yawMix)/4;
        pre=base+yawMix*trim;
        nominal=-mean(base)*sind(cmd(i,5));
        before(end+1)=limit(pre,nominal); %#ok<SAGROW>
        after(end+1)=limit(pre,gain*nominal); %#ok<SAGROW>
        measured(end+1)=cmd(i,4)-dot(base,sideMix)/4; %#ok<SAGROW>
    end
    assert(numel(after)>=40 && max(abs(after))<max(abs(before)));
    assert(max(abs(before-measured))<=8);
    fprintf('PASS run %s, %d batches: logged %+d..%+d, same-heading replay %+d..%+d -> %+d..%+d RPM.\n', ...
        stamps{k},numel(after),min(measured),max(measured),min(before),max(before),min(after),max(after));
end
fprintf('Fixed-input replay. Actual heading, lateral error and stopping distance require a field run.\n');

function out=limit(rpm,offset)
    pos=rpm([1 4]); neg=rpm([2 3]);
    lo=max([-pos neg-417]);
    hi=min([417-pos neg]);
    out=min(hi,max(lo,round(offset)));
end
