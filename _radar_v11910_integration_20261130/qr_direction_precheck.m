clear
v=400;
for y=[300 350]
    scan=[1200 y];
    for side=[-1 1]
        p=scan+[-side*160 0];
        q=scan+[side*160 0];
        assert(dot(scan-p,q-scan)==160^2);
        assert(all(abs((q-scan)/160*v)==[400 0]));
        q=p;
        assert(dot(scan-p,q-scan)==-160^2);
        assert(norm(v*(scan-p)/160-v*(q-scan)/160)==800);
        assert(all([p(1) q(1)]>960 & [p(1) q(1)]<1440));
    end
    assert(dot(scan-[1200 240],[1200 720]-scan)>0);
    assert(dot(scan-[1200 720],[1200 720]-scan)<0);
    assert(dot(scan-[1200 240],[1360 y]-scan)==0);
end
assert(300+141.5+127*sind(1)+7<480);
fprintf('PASS: Y300/Y350 straight through, reverse stop, perpendicular stop, occupied-cell clearance\n');
minimum_ramp=max(1.5*v/2500,sqrt(6*v/12000));
assert(25<0.5*v*minimum_ramp);
fprintf('PASS: 25 mm leg cannot reach 400 mm/s from rest, zero-speed QR fallback required\n');
ex=127+141.5*sind(1)+7;
ey=141.5+127*sind(1)+7;
assert(1360+ex>1440 && 350+ey>480);
assert(1200+ex<1440 && 240+ey<480);
fprintf('PASS: side obstacle can reject lateral scan splice while centerline parking remains clear\n');
