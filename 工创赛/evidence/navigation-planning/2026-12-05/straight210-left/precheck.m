% Verify the existing straight-debug soft-acceleration profile for left motion.
folder=fileparts(mfilename('fullpath'));
source=fullfile(folder,'..','..','..','..','..','3.stm32f407工程','CHASSIS','USER','app_speed_trial160.inc');
rows=regexp(fileread(source),'(?s)#if APP_SPEED_TRIAL160_DIRECTION == 2U && VEHICLE_SPEED_TRIAL160_LEFT_SOFT_ACCEL\s*(.*?)#else','tokens','once');
values=sscanf(regexprep(rows{1},'[^0-9]+',' '),'%d');
rpm=reshape(values,4,[])';
assert(isequal(size(rpm),[31 4]) && max(rpm(:))==397);
assert(all(all(rpm(end-1:end,:)==0)));
travel=sum(mean(rpm,2))*.08*pi*77/60;
assert(abs(travel-2100)<2);
limit=min(20,min(rpm,[],2));
for error=[-180 -20 -1 0 1 20 180]
    for rate=[-360 -50 -1 0 1 50 360]
        trim=round(max(-limit,min(limit,1.50*error-0.30*rate)));
        adjusted=rpm+trim.*[-1 -1 1 1];
        assert(all(adjusted(:)>=0 & adjusted(:)<=417));
        assert(all(all(adjusted(end-1:end,:)==0)));
    end
end
fprintf('PASS nominal %.2f mm, 397 RPM reference and 49 P/D envelope cases\n',travel);
