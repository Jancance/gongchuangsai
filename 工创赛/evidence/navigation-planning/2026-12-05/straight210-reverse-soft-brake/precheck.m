% Reverse reference at 1600 mm/s peak. Compare the 80 ms wheel averages.
folder=fileparts(mfilename('fullpath'));
baseline=readmatrix(fullfile(folder,'..','straight210-reverse','reference_rpm.csv'));
peak=1600;
ramp=[.24 .40 .24];
for blend=[.24 .40]
    braking=[blend .40 blend];
    cruise=2100/peak-0.5*(sum(ramp)+sum(braking));
    limits=[ramp cruise braking];
    ja=peak/(ramp(1)*(ramp(1)+ramp(2)));
    jd=peak/(braking(1)*(braking(1)+braking(2)));
    jerk=[ja 0 -ja 0 -jd 0 jd];
    edge=[0 cumsum(limits)];
    t=(0:.02:ceil(edge(end)/.08)*.08+.14)';
    x=zeros(size(t)); v=x;
    for n=1:numel(limits)
        dt=max(0,min(limits(n),t-edge(n)));
        coast=max(0,t-edge(n+1));
        x=x+jerk(n)*(dt.^3/6+dt.^2/2.*coast+dt/2.*coast.^2);
        v=v+jerk(n)*(dt.^2/2+dt.*coast);
    end
    table=reshape(round((x(5:end)-x(1:end-4))/.08/(pi*77/60)),4,[])';
    travel=sum(mean(table,2))*.08*pi*77/60;
    drop=-diff(table);
    low=table(1:end-1,:)<=120 & table(1:end-1,:)>0;
    rr=drop(:,2);
    tailDrop=max(drop(low));
    rrTail=max(rr(low(:,2)));
    assert(cruise>0 && abs(x(end)-2100)<1e-5 && abs(v(end))<1e-5);
    assert(all(v>=-1e-5) && max(v)<=1600+1e-5);
    assert(max(table(:))==397 && min(table(:))==0 && all(all(table(end-1:end,:)==0)));
    assert(abs(travel-2100)<2 && size(table,1)*4+8<=160);
    assert(all(all(diff(table(14:end,:))<=0)));
    limit=min(20,min(table,[],2));
    assert(all(all(table-limit>=0 & table+limit<=417)));
    if blend==.24
        assert(isequal(table,baseline));
        oldTail=tailDrop; oldRrTail=rrTail;
    else
        assert(isequal(table(1:13,:),baseline(1:13,:)));
        assert(tailDrop<oldTail && rrTail<oldRrTail);
        writematrix(table,fullfile(folder,'reverse_rpm.csv'));
    end
    fprintf('PASS blend=%.2f brake_start=%.4f brake_end=%.4f decel=%.1f jerk=%.1f wheel_drop=%d tail_drop=%d right_rear_tail_drop=%d travel=%.2f batches=%d\n', ...
        blend,edge(5),edge(end),jd*blend,jd,max(drop(:)),tailDrop,rrTail,travel,size(table,1));
end
