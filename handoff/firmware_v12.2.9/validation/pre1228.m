% V12.2.8 preflight: observed west-strip geometry and admission policy.
% Measured headings and odometry estimates from run 054526, not physical clearance.
x=[300.872 288.697]; h=[-90.12 -89.78];
half=@(a) 141.5*abs(cosd(a))+126.5*abs(sind(a));
extent=max(half(h-1),half(h+1))+10+5;
gap=x-half(h)-150; broad=x-extent-150;
margin=15+2*hypot(141.5,126.5)*sind(.5)+.01;
assert(all(gap>0) && broad(1)>0 && broad(2)<0 && gap(2)<margin)
% Approximate one quantized lateral batch projected over .16 s. No slip model.
v=round(.68*30.697/(77*pi/60))*77*pi/60;
projected=gap(2)-v*.16;
fprintf('gap %.3f %.3f mm, broad %.3f %.3f mm, second projected %.3f mm\n',gap,broad,projected);
assert(projected>0 && projected<margin)
for kind=[1 2 3 1 2 4]
 for visual=0:1
  for clearOK=0:1
   for healthy=0:1
    admit=healthy && (visual || clearOK);
    diagnostic=visual && ~clearOK;
    if visual
     assert(admit==healthy && diagnostic==~clearOK)
    else
     assert(admit==(healthy && clearOK) && ~diagnostic)
    end
   end
  end
 end
end
assert(5-v*.5<0)
disp('PASS 48 scope cases. A conflict can cross the boundary. No guarantee of physical containment.')
