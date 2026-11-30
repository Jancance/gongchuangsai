% Offline reference comparison for a stationary quarter-turn into a line.
clear; close all
d=0.005; t=(0:d:4)'; kp=2.430; radius=209; mmPerRpm=pi*77/60;
half=[141.5,127]; budget=7; batch=0.080; refEnd=2.080;
boxes=[550 550 1000 1000; 550 1400 1000 1850; 1400 550 1850 1000;
    1400 1400 1850 1850; 0 910 150 1490; 910 2250 1490 2400];
names={'zone2 grid0 east','raw to coarse west','central cross west','near lower field edge'};
centers=[240 240;2120 1260;1200 1200;240 150];
direction=[1 0;-1 0;-1 0;1 0];
goals=[90 0 90 0];
% Options define earliest eligible batch, not a fixed delay to drive by.
gates=[2 6; 3 8; 5 12];
vCap=400; ramp=0.45;
rows=[];
for s=1:size(gates,1)
    for lag=[0.025 .08 .14]
        for authority=[.75 1]
            for turnSign=[-1 1]
                for dwell=[0 .08 .16]
                    % Tail test starts with 10 deg remaining. Angular dynamics
                    % are synthetic and independent of translation and slip.
                    e=zeros(size(t)); w=e;
                    e(1)=10; w(1)=kp*e(1);
                    for k=2:numel(t)
                        w(k)=w(k-1)+d*(authority*kp*e(k-1)-w(k-1))/lag;
                        e(k)=e(k-1)-d*w(k);
                    end
                    quiet=find(abs(e)<=1 & abs(w)<=1.5,1);
                    eligible=find(abs(e)<=gates(s,1) & abs(w)<=gates(s,2),1);
                    assert(~isempty(quiet) && ~isempty(eligible));
                    gateAt=ceil(t(eligible)/batch)*batch;
                    early=gateAt;
                    % Model the tail as beginning 1.0 s into the 2.08 s turn.
                    % Report sensitivity to zero-confirmation separately.
                    baseline=max(refEnd/2-1,ceil(t(quiet)/batch)*batch)+dwell;
                    early=min(early,baseline);
                    [xe,ve]=profile(t-early,vCap,ramp);
                    [xb,vb]=profile(t-baseline,vCap,ramp);
                    sample=t>=early & t<=max(t(quiet),early)+batch;
                    assert(any(sample));
                    B=4*(1:20);
                    assert(max(diff(ve)/d)<=2500);
                    assert(max(abs(diff(ve,2))/d^2)<=12000);
                    for c=1:size(centers,1)
                        yaw=goals(c)-turnSign*e;
                        u=direction(c,:);
                        f=ve.*(u(1)*cosd(yaw)+u(2)*sind(yaw));
                        l=ve.*(-u(1)*sind(yaw)+u(2)*cosd(yaw));
                        rw=radius*deg2rad(turnSign*kp*e);
                        rpm=[f+l-rw,f-l+rw,f-l-rw,f+l+rw]/mmPerRpm;
                        rpmBound=max(max(abs(rpm(sample,:))))+30*sqrt(2)/mmPerRpm;
                        % Cover nominal remaining-angle tracking plus +/- 1 deg.
                        clearance=inf;
                        for h=-1:0.25:1
                            y=yaw(sample)+h;
                            ex=half(1)*abs(cosd(y))+half(2)*abs(sind(y))+budget;
                            ey=half(1)*abs(sind(y))+half(2)*abs(cosd(y))+budget;
                            pos=centers(c,:)+xe(sample)*u;
                            lo=pos-[ex ey]; hi=pos+[ex ey];
                            delta=[lo,2400-hi];
                            for b=1:size(boxes,1)
                                delta(:,end+1)=max([lo-boxes(b,3:4),boxes(b,1:2)-hi],[],2);
                            end
                            clearance=min(clearance,min(delta(:)));
                        end
                        rows(end+1,:)=[s c lag authority turnSign dwell baseline-early ...
                            t(quiet)-early max(xe(t<=t(quiet))) rpmBound clearance]; %#ok<SAGROW>
                    end
                    if s==2 && lag==.08 && authority==1 && turnSign==1 && dwell==.08
                        show=struct('e',e,'w',w,'xe',xe,'ve',ve,'xb',xb,'vb',vb, ...
                            'early',early,'base',baseline,'quiet',t(quiet));
                    end
                end
            end
        end
    end
end
for s=1:size(gates,1)
    a=rows(rows(:,1)==s & rows(:,2)==1,:);
    fprintf('Gate %.0f deg / %.0f deg/s: same-distance lead %.3f..%.3f s, before quiet %.3f..%.3f s, overlap travel <=%.2f mm, blended wheel bound %.1f RPM.\n', ...
        gates(s,:),min(a(:,7)),max(a(:,7)),min(a(:,8)),max(a(:,8)),max(a(:,9)),max(a(:,10)));
    for c=1:numel(names)
        a=rows(rows(:,1)==s & rows(:,2)==c,:);
        fprintf('  %-22s min overlap clearance %+7.2f mm\n',names{c},min(a(:,11)));
    end
end
safe=rows(:,2)~=2 | rows(:,1)<3;
assert(all(rows(safe,11)>0) && all(rows(:,10)<680));
assert(any(rows(rows(:,2)==2 & rows(:,1)==3,11)<0));
fprintf('PASS: %d combinations, comparison baseline permits early completion and starts on the quiet batch plus 0/80/160 ms zero confirmation assumption.\n',size(rows,1));
fprintf('Nominal 3 deg gate: early %.3fs, measured quiet %.3fs, serial baseline %.3fs, actual overlap %.3fs. Times are from synthetic tail start.\n',show.early,show.quiet,show.base,show.quiet-show.early);
here=fileparts(mfilename('fullpath'));
columns={'gate_id','route_id','lag_s','yaw_authority','turn_sign','zero_confirmation_s','time_lead_s','before_quiet_s','travel_before_quiet_mm','wheel_bound_rpm','clearance_mm'};
writecell([columns;num2cell(rows)],fullfile(here,'turn_into_line_cases.csv'));
fig=figure('Visible','off','Color','w','Position',[100,100,950,620]);
tl=tiledlayout(2,1,'TileSpacing','compact');
nexttile; plot(t,show.e,'LineWidth',1.8); hold on; xline(show.early,'--'); xline(show.quiet,':');
ylabel('Remaining yaw (deg)'); grid on; xlim([0 2.1]); title('Stationary 90-degree turn into a straight line, synthetic tail');
nexttile; plot(t,show.ve,t,show.vb,'LineWidth',1.8); hold on; xline(show.quiet,':');
ylabel('Straight speed (mm/s)'); xlabel('Seconds from start of simulated yaw tail'); xlim([0 2.1]); grid on;
legend('Early straight','After zero confirmation','Yaw quiet','Location','southeast');
print(fig,fullfile(here,'turn_into_line_comparison.png'),'-dpng','-r130');
function [x,v]=profile(time,cap,ramp)
    u=max(0,min(1,time/ramp));
    v=cap*u.^2.*(3-2*u);
    x=cap*(ramp*(u.^3-.5*u.^4)+max(0,time-ramp));
end
