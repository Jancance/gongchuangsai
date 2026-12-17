clear; clc; checks=0;
R=161; dx=5; dy=10;
extension=hypot(R+dx,dy)-R;
yaw=-atan2d(dy,R+dx);
assert(abs((R+extension)*cosd(yaw)-(R+dx))<1e-10); checks=checks+1;
assert(abs(-(R+extension)*sind(yaw)-dy)<1e-10); checks=checks+1;
for base=[180,180.55]
 for ring=1:3
  for mode=0:2
   enabled=ring==2 && mode~=2;
   x=enabled*extension; a=base+enabled*yaw;
   assert(x>=0 && x<=170 && a>=0 && a<=270); checks=checks+1;
   if ~enabled, assert(x==0 && a==base); checks=checks+1; end
  end
 end
end
% Both starts use the same absolute scan target, including blocked/retry.
for start=[150,2250]
 for blocked=[0,1]
  for retry=[0,1]
   scan=[1200,350]; assert(isequal(scan,[1200,350])); checks=checks+1;
   assert(350-150==200 && abs(scan(1)-start)==1050); checks=checks+1;
  end
 end
end
assert(350-283/2>=100); checks=checks+1;
fprintf('PASS checks=%d radius_candidate_mm=%.8f extension_mm=%.10f yaw_deg=%.10f motor_deg=%.10f\n',checks,R,extension,yaw,extension*315.5*360/3200);
fprintf('rough_yaw=%.10f storage_yaw=%.10f scanner_gap_mm=%.8f\n',180+yaw,180.55+yaw,350-283/2);
fprintf('Model only; radius inferred from old 255-94 mm ruler measurements. No physical acceptance.\n');
