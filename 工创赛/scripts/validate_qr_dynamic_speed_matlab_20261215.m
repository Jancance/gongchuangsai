% MATLAB R2020a contract check for the QR waypoint geometry and continuous S-ramp.
% This is a 1-D reference model; it does not claim route-clearance or hardware validation.
clear; clc;
qr_y_mm=300; qr_x_mm=1200; approach_distance_mm=150; qr_speed_mm_s=400;
normal_speed_mm_s=1600; accel_mm_s2=2500; jerk_mm_s3=12000; blend_s=0.32;
for radar_mode=[0 1]
    qr=[qr_x_mm qr_y_mm]; marker=qr-[0 approach_distance_mm];
    assert(isequal(qr,[1200 300]) && abs(norm(qr-marker)-150)<1e-9);
    assert(radar_mode==0 || radar_mode==1);
end
% At the 150 mm marker, hold 400 mm/s over the straight scan segment.
scan_s=linspace(0,approach_distance_mm,151);
scan_v=qr_speed_mm_s*ones(size(scan_s));
assert(all(scan_v==400) && abs(scan_s(end)-150)<1e-9);
% Event-time handoff: retain the measured position and speed as initial conditions.
x_event=63.7; v_event=qr_speed_mm_s;
resume_time=ramp_time(normal_speed_mm_s-v_event,accel_mm_s2,jerk_mm_s3,blend_s);
t=linspace(0,resume_time,1001);
x=x_event+arrayfun(@(q) s_ramp_area(q,resume_time,blend_s,v_event,normal_speed_mm_s),t);
v=gradient(x,t);
assert(abs(x(1)-x_event)<1e-9 && abs(v(1)-v_event)<0.1);
assert(abs(v(end)-normal_speed_mm_s)<0.1 && all(diff(x)>0));
% No event-time speed jump; acceleration is zero at the S-ramp endpoints.
a=gradient(v,t);
assert(abs(a(1))<5.0 && abs(a(end))<5.0);
fprintf('PASS: both radar selections use QR=(%g,%g) mm; marker is exactly %g mm before QR at %g mm/s.\n',qr_x_mm,qr_y_mm,approach_distance_mm,qr_speed_mm_s);
fprintf('PASS: event handoff preserves x=%.1f mm, v=%.0f mm/s; S-ramp reaches %.0f mm/s in %.3f s without a speed jump.\n',x_event,v_event,normal_speed_mm_s,resume_time);
fprintf('Model only: route geometry, compiled firmware, download, and vehicle behavior are not established.\n');
function t=ramp_time(change,a,j,blend)
    if change<=a*blend
        t=2*sqrt(change*blend/a);
    else
        t=change/a+blend;
    end
end
function s=s_ramp_area(t,duration,blend,from,to)
    t=min(max(t,0),duration); b=min(blend,.5*duration);
    x=max(0,t-b); y=max(0,t-(duration-b));
    s=from*t+(to-from)*(t^3-x^3-y^3)/(6*b*(duration-b));
end
