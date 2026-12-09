% Ideal seven-phase reference precheck for smoother CW/CCW 90-degree turns.
% This uses the exact MotionProfile_Prepare equations, without a wheel plant.
root=fileparts(mfilename('fullpath'));
outdir=fullfile(root,'smooth_profile_precheck_20261129');
if ~exist(outdir,'dir'),mkdir(outdir);end
limits=[190 1000 12000; 190 700 7000; 170 600 6000; 160 500 5000; 150 450 4500];
rows=cell(size(limits,1),9);
for i=1:size(limits,1)
    p=make_profile(90,limits(i,:));
    rows(i,:)={limits(i,1),limits(i,2),limits(i,3),p.duration,p.tj, ...
        p.peak_speed,p.peak_accel,p.peak_jerk,p.peak_speed*418/(6*77)};
end
T=cell2table(rows,'VariableNames',{'V_limit_dps','A_limit_dps2','J_limit_dps3', ...
    'reference_duration_s','jerk_rise_time_s','actual_peak_speed_dps', ...
    'actual_peak_accel_dps2','actual_peak_jerk_dps3','peak_wheel_rpm_ideal'});
writetable(T,fullfile(outdir,'summary.csv'));
result=struct('matlab_version',version,'model','exact firmware seven-phase ideal reference only', ...
    'candidates',table2struct(T),'limitations',{{ ...
        'No motor, wheel stagger, tire, battery, CAN, HWT filter or stopping dynamics are modeled.', ...
        'Values are profile reference metrics, not vehicle response or smoothness acceptance.', ...
        'The existing assumed-plant sweep failed to match the measured P2.750 D0 vehicle endpoint; it is excluded from candidate ranking.'}});
fid=fopen(fullfile(outdir,'result.json'),'w','n','UTF-8');
assert(fid>=0);fwrite(fid,jsonencode(result),'char');fclose(fid);
disp(T);

function p=make_profile(distance,limits)
v=limits(1);a=limits(2);j=limits(3);
tj=min(a/j,sqrt(v/j));ta=max(0,v/(j*tj)-tj);tv=0;
minDist=v*(2*tj+ta);
if distance>=minDist
    tv=(distance-minDist)/v;
else
    tj=a/j;
    if distance>=2*a*tj*tj
        ta=max(0,0.5*(sqrt(tj*tj+4*distance/a)-3*tj));
    else
        tj=(distance/(2*j))^(1/3);ta=0;
    end
    v=j*tj*(tj+ta);
end
d=[tj ta tj tv tj ta tj];s=[1 0 -1 0 -1 0 1];
q=0;speed=0;accel=0;peakA=0;peakJ=0;t=0;
for k=1:7
    dt=d(k);jerk=s(k)*j;
    q=q+speed*dt+0.5*accel*dt^2+jerk*dt^3/6;
    speed=speed+accel*dt+0.5*jerk*dt^2;
    accel=accel+jerk*dt;peakA=max(peakA,abs(accel));t=t+dt;
end
assert(abs(q-distance)<0.01 && abs(speed)<0.01 && abs(accel)<0.01);
p=struct('duration',t,'tj',d(1),'peak_speed',v,'peak_accel',peakA,'peak_jerk',j);
end
