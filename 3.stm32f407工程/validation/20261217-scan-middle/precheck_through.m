clear;clc;checks=0;
% Retain the existing grid-center staging node instead of replacing it with
% the QR node. The local corner remains before the scan, whose two adjacent
% segments are then collinear; the QR node itself needs no corner trimming.
scan=[1200,350];stage=[1200,240];after=[1200,720];
for side=[240,720,1680,2160]
 before=[side,240];u=(stage-before)/norm(stage-before);v=[0,1];
 trim=min([160,.4*norm(stage-before),.4*norm(scan-stage)]);
 assert(trim==44);checks=checks+1;
 controls=zeros(6,2);
 for i=0:2
  controls(i+1,:)=stage-u*trim*(3-i)/3;
  controls(4+i,:)=stage+v*trim*(i+1)/3;
 end
 assert(all(controls(:,2)<=284) && controls(end,2)<scan(2));checks=checks+1;
 % Existing quintic Bezier joins the following vertical line with zero
 % endpoint second derivative and parallel first derivative.
 d=5*diff(controls);dd=4*diff(d);
 assert(abs(d(end,1))<1e-10 && d(end,2)>0 && norm(dd(end,:))<1e-10);checks=checks+1;
 assert(det([scan-stage;after-scan])==0 && dot(scan-stage,after-scan)>0);checks=checks+1;
end
fprintf('PASS checks=%d scan=[1200,350] corner_exit_y=284 pre_scan_straight_mm=66\n',checks);
fprintf('Existing limit, acceleration, jerk, sweep and fallback code remains responsible for feasibility. No vehicle motion claim.\n');
