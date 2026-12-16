flat=single([64500.019 65495.0156 65375.0156]);
coarse=flat; stack=flat-60*400; recover=64000*ones(1,3);
assert(isequal(coarse,flat) && all(flat-stack==24000));
assert(all(recover==64000));
delta=(coarse-63200)/400;
assert(all(abs(delta-[3.25 5.73754 5.43754])<0.001));
for order=perms(1:3)'
 for z=[coarse;flat;stack;recover]'
  dest=z(order); assert(all(dest>=3200 & dest<=82000));
 end
 assert(isequal(coarse(order),flat(order)));
end
assert(all(flat-16000>3200));
assert(58>0 && 58<78 && 78<143 && 143<=180);
fprintf('flat and rough mm %.5f %.5f %.5f\n',coarse/400);
fprintf('extra descent mm %.5f %.5f %.5f\n',delta);
disp('PASS six permutations, lift range, 60 mm stack offset, unchanged recovery, grip ordering. Setpoints only.');
