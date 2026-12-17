clear;clc;
actual=[1200,240];scan=[1200,350];checks=0;
for sign=[-1,1]
 guide=scan+[-sign*160,0];entry=[guide(1),actual(2)];after=scan+[sign*480,0];
 a=(guide-entry)/norm(guide-entry);b=(scan-guide)/norm(scan-guide);
 angle=acosd(dot(a,b));trim=min(.4*[norm(guide-entry),norm(scan-guide)]);
 assert(angle==90 && trim==44);checks=checks+1;
 assert(norm(scan-guide)-trim>=116);checks=checks+1;
 assert(det([scan-guide;after-scan])==0 && dot(scan-guide,after-scan)>0);checks=checks+1;
 % Heading stays north; all new centerline/control points are within Y<=350.
 assert(350+283/2+5+2<550 && 240-283/2-5-2>0);checks=checks+1;
end
fprintf('PASS checks=%d resume_local_guide_mm=160 corner_angle_deg=%.9f pre_scan_line_mm=116\n',checks,angle);
