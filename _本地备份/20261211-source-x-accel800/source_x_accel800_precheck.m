clear
travel=65*315.5*360/3200;
rpm=250;
estimate=@(distance,V,A) ceil(1000*(distance/(6*V)+V/A));
old=estimate(travel,rpm,600);
new=estimate(travel,rpm,800);
assert(old==1955 && new==1851 && old-new==104);
assert(travel/(6*rpm)>rpm/600 && travel/(6*rpm)>rpm/800);
assert(ceil(0.10*old)==196 && ceil(0.10*new)==186);
for addr=[5 6]
 for same_group=[0 1]
  for competition_pick=[0 1]
   for kind=[3 5 15 16 20]
    for observe=[0 1]
     for rough=[0 1]
      for limited=[0 1]
       candidate=addr==6 && same_group && competition_pick && kind==3;
       if addr==5
           baseline=45055;
       elseif observe
           baseline=100;
       elseif rough
           baseline=200;
       elseif limited
           baseline=600;
       else
           baseline=500; % representative unscoped parameter
       end
       accel=baseline;
       if addr==6 && ~observe && ~rough && candidate
           accel=800;
       end
       assert((accel==800)==(candidate && ~observe && ~rough));
       assert(accel==800 || accel==baseline);
      end
     end
    end
   end
  end
 end
end
fprintf('PASS: 320 scope cases, 65 mm X model 1955 to 1851 ms, pregrip scheduler 196 to 186 ms.\n');
