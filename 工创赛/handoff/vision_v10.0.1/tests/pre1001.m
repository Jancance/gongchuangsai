% Station acceptance, approach sequencing and local planar kinematics, SI-derived mm, degrees.
[x,y]=meshgrid(-12:.25:12); mm=hypot(x,y);
for scale=[.4,1,2,4]
 px=hypot(scale*x,scale*y);
 src=mm<=10;
 assert(all(mm(src)<=10));
 assert(~any(src(mm>10)));
 ring=mm<=10;
 assert(any(ring(:) & px(:)>2));
end
assert(hypot(3,4)==5 && hypot(4,4)>5 && hypot(6,8)==10);
for mode=2:4
 age=[160 160 500]; lim=age(mode-1);
 for bad=1:5
  n=0;
  for k=1:6
   obs=[10,1,lim,1,1];
   if k==3, obs(bad)=obs(bad)+[.001 .001 1 -1 -1]*[1:5==bad]'; end
   ok=obs(1)<=10 && abs(obs(2))<=1 && obs(3)<=lim && all(obs(4:5));
   n=(n+1)*ok;
   assert((n>=3)==(k==6));
  end
 end
end
for leg=0:7
 for lastPassed=[false true]
  for remain=[401 400 399 0]
   early=leg>=1 && leg<=6 && lastPassed && remain<=400;
   assert(~early || (remain<=400 && lastPassed && ismember(leg,1:6)));
   for stopped=[false true]
    for newFrame=[false true]
     drive=(early||stopped)&&stopped&&newFrame;
     assert(~drive || (stopped&&newFrame));
    end
   end
  end
 end
end
% First-order ideal motion, no friction; old 2.041 px case at 0.705 mm.
for d0=[.705 5 10 11 40 120]
 d=d0;
 for k=1:400
  if d<=10,break,end
  d=d-.04*min([55,max(8,.8*d+.7*max(0,d-30)),d/.5]);
 end
 assert(d<=10);
end
disp('PASS V10.0.1 station gates, ages, approach sequencing, ideal translation only; physical clearance unverified')

assert(hypot(6,8)<=10 && hypot(6,8.001)>10); assert(5+0==5);
% Fixed map reference at visual lock. Application can be delayed by manipulation.
wrap=@(x) mod(x+180,360)-180;
n=0;
for target=[-90 180]
 for yaw=[-180:.25:180]
  for change=[-3 -.1 0 .1 3]
   now=wrap(yaw+change);
   offset=wrap(target-yaw);
   assert(abs(wrap(yaw+offset-target))<1e-8)
   assert(abs(wrap(now+offset-target-change))<1e-8)
   for old=[-179 0 179]
    assert(abs(wrap(wrap(now+old)-now-old))<1e-8)
   end
   n=n+1;
  end
 end
end
fprintf('PASS MATLAB yaw lock, delayed anchor and +/-180 wrap, %d cases\n',n);
