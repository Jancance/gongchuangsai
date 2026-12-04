% 2100 mm left trial with a 1400 mm/s peak and the existing ramp durations.
folder=fileparts(mfilename('fullpath'));
peak=1400;
ramp=[.40 .40 .40];
braking=[.24 .40 .24];
cruise=2100/peak-0.5*(sum(ramp)+sum(braking));
limits=[ramp cruise braking];
ja=peak/(ramp(1)*(ramp(1)+ramp(2)));
jd=peak/(braking(1)*(braking(1)+braking(2)));
jerk=[ja 0 -ja 0 -jd 0 jd];
edge=[0 cumsum(limits)];
t=(0:.02:ceil(edge(end)/.08)*.08+.22)';
x=zeros(size(t)); v=x;
for n=1:numel(limits)
    dt=max(0,min(limits(n),t-edge(n)));
    coast=max(0,t-edge(n+1));
    x=x+jerk(n)*(dt.^3/6+dt.^2/2.*coast+dt/2.*coast.^2);
    v=v+jerk(n)*(dt.^2/2+dt.*coast);
end
rpm=reshape(round((x(5:end)-x(1:end-4))/.08/(pi*77/60)),4,[])';
travel=sum(mean(rpm,2))*.08*pi*77/60;
assert(abs(x(end)-2100)<1e-5 && abs(v(end))<1e-5 && abs(travel-2100)<2);
assert(cruise>0 && max(v)<=peak+1e-5 && min(v)>=-1e-5);
assert(min(rpm(:))==0 && max(rpm(:))==347 && all(all(rpm(end-1:end,:)==0)));
assert(size(rpm,1)*4+8<=160);
limit=min(20,min(rpm,[],2));
for error=[-180 -20 -1 0 1 20 180]
    for rate=[-360 -50 -1 0 1 50 360]
        trim=round(max(-limit,min(limit,1.50*error-0.30*rate)));
        adjusted=rpm+trim.*[-1 -1 1 1];
        assert(all(adjusted(:)>=0 & adjusted(:)<=367));
        assert(all(all(adjusted(end-1:end,:)==0)));
    end
end
writematrix(rpm,fullfile(folder,'left_rpm.csv'));
fprintf('PASS nominal %.2f mm, %d RPM peak, %d batches, 49 P/D envelope cases\n',travel,max(rpm(:)),size(rpm,1));
