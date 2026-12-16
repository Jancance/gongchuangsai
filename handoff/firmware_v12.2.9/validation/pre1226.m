% 1 ms controller clock. Model scheduled release and rough recovery, no actuator dynamics.
for step=[1 3 10 17]
 for start=[0 2^32-100]
  for batch=1:2
   for item=1:3
    for mode=0:2
     for pickup=[false true]
      if pickup && mode~=1,continue;end
      t=0:step:750;
      elapsed=mod(mod(start+t,2^32)-start,2^32);
      command=t(find(elapsed>=500,1));
      after=120-20*pickup;
      lift=t(find(t>=command+after,1));
      assert(command>=500 && command<500+step)
      assert(lift-command>=after && lift-command<after+step)
      assert(~any(elapsed(t<500)>=500))
     end
    end
   end
  end
 end
end
disp('PASS 500 ms before release, 500 ms before rough pickup, 120/100 ms after, tick wrap')
