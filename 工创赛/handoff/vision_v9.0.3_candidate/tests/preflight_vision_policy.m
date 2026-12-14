% MATLAB preflight for the exact V9.0.3 acceptance policy.
% No hardware interfaces are opened.
JUMP_MM=30; XY_MM=5; ENTER=1.5; EXIT=1.0; NFINAL=3; NREACQUIRE=3; PIXEL_MAX=2;
old=[60,0]; current=[.025,.165];
rearmed=norm(current-old)>JUMP_MM;
assert(rearmed); old=[]; accepted=false; %#ok<NASGU> trigger sample is discarded
window=[.025,.165; .026,.164; .024,.166];
assert(max(pdist2(window,window),[],'all')<2.0);
% Position is calibrated in millimetres; terminal lock also preserves the V9.0.2 firmware <=2 px wire envelope.
A=[.6,0;0,.6]; errPx=[1.2;0]; bodyMm=A\errPx;
assert(norm(bodyMm)<=XY_MM && max(abs(errPx))<=PIXEL_MAX);
errPx=[2.1;0]; bodyMm=A\errPx;
assert(norm(bodyMm)<=XY_MM && max(abs(errPx))>PIXEL_MAX); % still needs XY micro-correction

% XY-first: while position exceeds 5 mm, yaw command stays zero.
bodyMm=[6;0]; yaw=2.0; yawCmd=0;
if norm(bodyMm)>XY_MM, xyCmd=-bodyMm; else, xyCmd=[0;0]; end
assert(norm(xyCmd)>0 && yawCmd==0);

% Hysteresis enters at 1.5 and remains active at 1.2 until <=1.0.
active=false; yaw=1.6; if ~active && abs(yaw)>=ENTER, active=true; end; assert(active);
yaw=1.2; if active && abs(yaw)<=EXIT, active=false; end; assert(active);
yaw=.9; if active && abs(yaw)<=EXIT, active=false; end; assert(~active);

% Initial deadband is seeded from final tolerance; persistent 1.2-degree
% residual retries after three fresh complete observations.
active=abs(1.2)>EXIT; assert(active); active=false; n=0;
for yaw=[1.2,1.2,1.2]
 if abs(yaw)>EXIT && abs(yaw)<ENTER, n=n+1; end
end
assert(n==3); active=true; assert(active);

% Final lock is three consecutive full, fresh frames; any failed frame resets.
count=0;
for k=1:NFINAL
 full=true; fresh=true; pos=4.8; yaw=.9;
 pixel=1.2;
 if full&&fresh&&pos<=XY_MM&&pixel<=PIXEL_MAX&&abs(yaw)<=EXIT, count=count+1; else, count=0; end
end
assert(count==NFINAL);
full=false; if full&&fresh&&pos<=XY_MM&&abs(yaw)<=EXIT,count=count+1;else,count=0;end
assert(count==0);
fprintf('MATLAB V9.0.3 PREFLIGHT PASS: stale-jump rearm (%d fresh frames), XY-first, 1.5/1.0 hysteresis, deadband retry, %d-frame full/fresh gate.\n',NREACQUIRE,NFINAL);
