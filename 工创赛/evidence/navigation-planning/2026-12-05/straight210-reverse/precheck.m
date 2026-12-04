% Static envelope of the established straight reference at reverse P/D.
folder=fileparts(mfilename('fullpath'));
rpm=readmatrix(fullfile(folder,'reference_rpm.csv'));
assert(isequal(size(rpm),[29 4]) && max(rpm(:))==397);
assert(all(all(rpm(end-1:end,:)==0)));
travel=sum(mean(rpm,2))*.08*pi*77/60;
assert(abs(travel-2100)<2);
limit=min(20,min(rpm,[],2));
for error=[-180 -20 -1 0 1 20 180]
    for rate=[-360 -50 -1 0 1 50 360]
        trim=round(max(-limit,min(limit,2.50*error-0.20*rate)));
        adjusted=rpm+trim.*[1 -1 1 -1];
        assert(all(adjusted(:)>=0 & adjusted(:)<=417));
        assert(all(all(adjusted(end-1:end,:)==0)));
    end
end
fprintf('PASS nominal %.2f mm, 397 RPM reference and 49 P/D envelope cases\n',travel);
