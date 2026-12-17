% Signed X at stopped rough yaw admission and visual observation.
scale=single(315.5)*360/3200;
old=single(17.75); lim=single(0.60)*scale;
x=single([-22 -21.31 -21.29 -19.41 -19.25 -17.75 0 17.75 17.76 19.25 22]);
assert(abs(single(-19.8)-single(-0.55))>old);
for scope=0:1
 for valid=0:1
  for ready=0:1
   accept=ready & (abs(x)<=old | (scope & valid & x<0 & abs(x)<=lim));
   expected=logical(ready) & (abs(x)<=old);
   if scope && valid && ready, expected(3:5)=true; end
   assert(isequal(accept,expected));
  end
 end
end
fprintf('PASS 88 model cases: old=%.2f retract=%.5f deg; not hardware validation\n',old,lim);
