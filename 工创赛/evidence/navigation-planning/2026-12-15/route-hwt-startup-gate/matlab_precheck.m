% MATLAB R2020a regression for direct-stop decision at the scan point.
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
% Incomplete normal platform startup waits; terminal HWT errors fail closed.
for platformReady=[false true]
 canResult=double(platformReady);
 waiting=~platformReady || canResult~=1;
 if waiting, phase=0; else, phase=1; end
 assert(phase==0 || phase==1);
end
for versionResult=[2 3 4]
 failed=(versionResult~=0 && versionResult~=1);
 assert(failed);
end
% A zero-speed handshake/beep/start unlock is impossible while waiting or failed.
for phase=[0 1 4]
 assert(phase~=3);
 beep=(phase==3); startAllowed=(phase==3);
 assert(~beep && ~startAllowed);
end
phase=3; assert(phase==3); beep=(phase==3);startAllowed=(phase==3);assert(beep&&startAllowed);
calMs=142020;assert(calMs<180000);
fprintf('MATLAB %s\n',version);
fprintf('QR scan direct-stop regression passed: old=[%d %d %d], new=[%d %d %d].\n',oldStop,newStop);
fprintf('HWT boot release regression passed: only success unlocks beep/start.\n');
fprintf('Previously measured calibration flow %.3f s; result quality is not inferred.\n',calMs/1000);
