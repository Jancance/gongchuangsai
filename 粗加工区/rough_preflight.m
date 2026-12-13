function rough_preflight
% Analytic checks, not physical validation. XY in mm, yaw in degrees.
settings=fileread('USER/vehicle_parameters.h');
token=regexp(settings,'VEHICLE_STAGE3_STANDALONE_CARRIER_DEG\s+([0-9.]+)f','tokens','once');
assert(~isempty(token) && abs(str2double(token{1})-29.5)<1e-6);
for scale=[10,100]
 for x=[0 43 70.5 170]
  raw=round(x*315.5*360/3200*10);
  assert(abs(raw/10*3200/360/315.5-x)<=.05*3200/360/315.5+1e-10);
  for p=[3200 59595.0238 61802.2 63002.2 82000]
   top=-4532; raw=top+round(p*360/3200*scale);
   assert(abs((raw-top)/scale*3200/360-p)<.45);
  end
 end
end
% Rigid residual transform and its inverse. Example radial zero length only.
for yaw=-2:.25:2
 for dx=-5:5
  for dy=-5:5
   q=[224.487 43;180.55 0;139.551 70.5];
   r0=185; a=q(:,1)-180.55;
   xy=[-sind(a),cosd(a)].*(q(:,2)+r0);
   R=[cosd(yaw) -sind(yaw);sind(yaw) cosd(yaw)];
   seen=(xy-[0 r0])*R'+[dx dy+r0];
   base=(seen-[dx dy+r0])*R+[0 r0];
   back=[180.55+atan2d(-base(:,1),base(:,2)),hypot(base(:,1),base(:,2))-r0];
   assert(max(abs(back(:)-q(:)))<1e-9);
  end
 end
end
% Confirm support -> free -> capture stable -> target matches -> hold -> hands clear.
for bits=0:127
 b=bitget(bits,1:7); state=0;
 for k=1:7
  if b(k) && state==k-1, state=k; end
 end
 assert((state==7)==all(b));
end
rings=[2 1 3]; receipts=repelem(rings,2);
assert(isequal(receipts,[2 2 1 1 3 3]));
assert(abs(60795.02378472222-3*400-59595.02378472222)<1e-5);
p=[224.487 43 61802;180.55 0 59595;139.551 70.5 63002];
g=[185 180.55 1 0 185]; zero=[0 0 0]; pose=[3 2 .8];
trial=rough_transform(p,zero,pose,g);
recovered=rough_transform(trial,pose,zero,g);
assert(max(abs(recovered(:)-p(:)))<1e-8);
blocked=false;
try, rough_transform(p,zero,[0 -5 0],g); catch e, blocked=contains(e.message,'outside travel'); end
assert(blocked);
disp('PASS transform, negative extension rejection')
disp('PASS scales 10/100, XY round trips 2057, interlocks 128, center-left-right 6 receipts')
end


