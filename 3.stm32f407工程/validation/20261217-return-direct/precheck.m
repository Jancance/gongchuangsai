% Last straight span only; vehicle-frame direction (5 deg existing window).
n=0;
for leg=1:8
 for yaw=[0 90 180 -90]
  for angle=[0 180 90 -90 45]
   for len=[940 960 960.25 1000 1400]
    dx=len*cosd(yaw+angle); dy=len*sind(yaw+angle);
    f=dx*cosd(yaw)+dy*sind(yaw); l=-dx*sind(yaw)+dy*cosd(yaw);
    cut=(leg==8 && hypot(dx,dy)>960 && abs(l)<=.08748866*abs(f));
    goal=len-20*cut;
    assert(goal==len-20*(leg==8 && len>960 && (angle==0 || angle==180)));
    assert(goal>0); n=n+1;
   end
  end
 end
end
for mask=0:31
 gate=logical(bitget(mask,1:5)); % reference ended, ACK, fresh, quiet, session
 for inside=[false true]
  done=all(gate); retry=false;
  assert(done==(mask==31) && ~retry); n=n+1;
 end
end
fprintf('PASS %d distance and stop-policy model cases; not physical arrival or motor dynamics\n',n);
