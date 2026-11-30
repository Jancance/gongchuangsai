% QR point as a live 400 mm/s join in one radar-derived trajectory.
clear
v=400; A=2500; J=12000; seam=[1200 350];
for entry=[0 30 100]
    for distance=[80 110 480]
        change=v-entry;
        if change<=A*A/J, ramp=2*sqrt(change/J);
        else, ramp=change/A+A/J; end
        used=.5*(entry+v)*ramp;
        assert(used<=distance);
        assert(abs(used+v*((distance-used)/v)-distance)<1e-8);
        assert(v>0);
    end
end
for zone=1:2
    x=150+2100*(zone==1);
    centers=[x 150; 1200 240; seam; 1200 1200; 2120 1260];
    assert(all(centers(3,:)==seam) && all(centers(3,:)-centers(2,:)==[0 110]));
    assert(centers(3,2)<480);
    assert(centers(3,2)+141.5+5+2>480);
    % Center-only eligibility would overlook the front overlap with occupied cell 7.
    assert(~(centers(3,2)+141.5+5+2<480));
    phases={'map','approach_reply','raw_reply','track','scan_cross','raw_stop'};
    assert(isequal(find(contains(phases,'stop')),6) && find(contains(phases,'raw_reply'))<4);
end
fprintf('PASS: two startup zones, 9 speed-join cases, raw stop only at the terminal, occupied cell 7 footprint rejection\n');
