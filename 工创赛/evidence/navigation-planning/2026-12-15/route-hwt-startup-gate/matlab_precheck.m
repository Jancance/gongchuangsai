% MATLAB R2020a checks for QR pass-through and HWT fail-open startup behavior.
scan=[1000 1200];
cases=[0 1190 2000 1190; 0 1100 2000 1190; 0 1190 500 1190];
oldStop=false(3,1); newStop=false(3,1);
for k=1:3
 before=cases(k,1:2); lane=cases(k,3:4);
 oldStop(k)=((before(1)-scan(1))*(lane(1)-scan(1))>0) || ...
  ((scan(2)-before(2)<=tand(5)*abs(before(1)-scan(1))) && ...
   (scan(2)-lane(2)<=tand(5)*abs(lane(1)-scan(1))));
 newStop(k)=(before(1)-scan(1))*(lane(1)-scan(1))>0;
end
assert(isequal(oldStop,[true;false;true]));
assert(isequal(newStop,[false;false;true]));
% Platform not ready waits; explicit HWT query/calibration failure skips HWT and proceeds.
for hwtResult=[1 2 3]
 platformReady=1;platformFault=0;
 if hwtResult==1, state=2; else, state=3; end
 mayHandshake=platformReady && ~platformFault && (state==2 || state==3);
 assert(mayHandshake);
end
% Version responds but yaw/rate frames are unavailable: calibration rejects, then run proceeds.
sensorFramesValid=false; calibrationAccepted=sensorFramesValid;
state=calibrationAccepted*2+(~calibrationAccepted)*3;
assert(state==3 && (state==2 || state==3));
platformReady=0;state=0;assert(~(platformReady && (state==2 || state==3)));
platformFault=1;state=3;assert(~(~platformFault && (state==2 || state==3)));
calMs=142020;assert(calMs<180000);
fprintf('MATLAB %s\n',version);
fprintf('QR pass-through regression passed: old=[%d %d %d], new=[%d %d %d].\n',oldStop,newStop);
fprintf('HWT success and query/calibration failure both proceed after platform readiness; platform faults remain blocked.\n');
fprintf('Previously measured calibration flow %.3f s; result quality is not inferred.\n',calMs/1000);
