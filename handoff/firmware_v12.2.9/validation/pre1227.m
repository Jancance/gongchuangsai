% Geometry and admission, no vehicle dynamics
a=[596 416]; b=[954 420]; c=[1313 423]; spacing=358.37;
assert(norm((a+c)/2-b)<1 && abs(norm(c-a)/spacing-2)<.05);
assert(norm(b-a)/spacing<1.15);
assert(norm(b-[964.97 539.89])>15);
assert(norm([1057 436]-[964.97 539.89])>.35*359.81);
assert(norm([1057 436]-[1050 440])<.35*359.81);
for t=[4999 5000]
 for row=0:1
  for fine=0:1
   for idle=0:1
    for x=[10 11 15 16]
     confirmed=row && x<=15 && t<5000;
     locked=confirmed && fine && idle && x<=10;
     assert(locked==(t==4999 && row && fine && idle && x==10));
    end
   end
  end
 end
end
disp('PASS geometry, reference, coarse/fine, stop and 5s boundary');
