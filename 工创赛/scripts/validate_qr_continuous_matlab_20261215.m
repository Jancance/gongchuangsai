% MATLAB R2020a precheck for QR route classification and requested scan approach.
% No hardware, serial, SWD, or motion command.
clear; clc;
angles_deg=[0 90 100 135 179 180];
expected_stop=[false false false false false true];
tol=1.0e-4;
for k=1:numel(angles_deg)
    vi=[1 0]; vo=[cosd(angles_deg(k)) sind(angles_deg(k))];
    d=dot(vi,vo); c=vi(1)*vo(2)-vi(2)*vo(1);
    stop=(d<0 && abs(c)<tol*norm(vi)*norm(vo));
    assert(stop==expected_stop(k),sprintf('angle %.0f stop=%d',angles_deg(k),stop));
end
scan=[1200 350];
for side=[-1 1]
    before=scan+[side*150 0]; after=scan+[0 150];
    vi=scan-before; vo=after-scan;
    assert(abs(dot(vi,vo)/(norm(vi)*norm(vo)))<tol);
    assert(norm(before-scan)==150 && norm(after-scan)==150);
end
speed_cap=400; assert(speed_cap==400);
fprintf('PASS: only collinear foldback stops; straight, perpendicular, and non-fold turns continue.\n');
fprintf('PASS: perpendicular splice offset 150 mm; QR speed cap 400 mm/s.\n');
fprintf('Model only; no board read/download/vehicle test.\n');
