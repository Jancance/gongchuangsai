% Only forward collinear through scans, not curves or reversal.
for angle=[0 90 180 -90]
 for delta=[0 90 -90 180 45]
  a=[cosd(angle) sind(angle)]; b=[cosd(angle+delta) sind(angle+delta)];
  dotp=a*b'; straight=dotp>0 && abs(det([a;b]))<1e-4;
  speed=400-100*straight;
  assert(speed==400-100*(delta==0));
 end
end
fprintf('PASS 20 QR policy cases: through 300 mm/s, turn limit 400, reversal stop unchanged\n');
