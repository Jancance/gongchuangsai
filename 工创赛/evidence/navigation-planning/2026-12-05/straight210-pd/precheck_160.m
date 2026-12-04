% Nominal 2100 mm reference using the established 1600 mm/s trial ramps.
folder=fileparts(mfilename('fullpath'));
for soft = 0:1
    ramp=[.24 .40 .24];
    if soft, ramp=[.40 .40 .40]; end
    braking=[.24 .40 .24];
    peak=1600;
    cruise=2100/peak-0.5*(sum(ramp)+sum(braking));
    limits=[ramp, cruise, braking];
    ja=peak/(ramp(1)*(ramp(1)+ramp(2)));
    jd=peak/(braking(1)*(braking(1)+braking(2)));
    jerk=[ja 0 -ja 0 -jd 0 jd];
    edge=[0 cumsum(limits)];
    t=(0:0.02:ceil(edge(end)/.08)*.08+.14)';
    x=zeros(size(t)); v=x;
    for i=1:numel(t)
        dt=max(0,min(limits,t(i)-edge(1:end-1)));
        for n=1:numel(dt)
            coast=max(0,t(i)-edge(n+1));
            x(i)=x(i)+jerk(n)*(dt(n)^3/6+dt(n)^2/2*coast+dt(n)/2*coast^2);
            v(i)=v(i)+jerk(n)*(dt(n)^2/2+dt(n)*coast);
        end
    end
    rpm=round((x(5:end)-x(1:end-4))/.08/(pi*77/60));
    table=reshape(rpm,4,[])';
    assert(abs(x(end)-2100)<1e-5 && abs(v(end))<1e-5);
    assert(all(diff(x)>=-1e-8) && max(v)<=1600+1e-5);
    assert(min(table(:))==0 && max(table(:))==397 && all(table(end,:)==0));
    assert(abs(sum(mean(table,2))*.08*pi*77/60-2100)<2);
    assert(size(table,1)*4+8<=160);
    lim=min(20,min(table,[],2));
    for side=[-1 1]
        for error=[-180 -10 -.999 0 .999 10 180]
            trim=round(max(-lim,min(lim,(.500+.001*side)*error)));
            assert(all(all(table-abs(trim)>=0 & table+abs(trim)<=417)));
        end
    end
    writematrix(table,fullfile(folder,sprintf('rpm_%d.csv',soft)));
    fprintf('PASS soft=%d duration=%.5f s cruise=%.5f s batches=%d peak=%d RPM nominal=%.2f mm\n', ...
        soft,edge(end),cruise,size(table,1),max(table(:)),sum(mean(table,2))*.08*pi*77/60);
end
