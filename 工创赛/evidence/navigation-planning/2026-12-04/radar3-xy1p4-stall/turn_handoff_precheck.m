% Isolated navigation-only handoff. All angles and wheel values are observations.
assert(zero_request(true, true, 4.8));
assert(zero_request(true, true, 5.0));
assert(~zero_request(true, true, 5.01));
assert(~zero_request(true, false, 0));
assert(~zero_request(false, true, 0));
for distance=[480, 850, 1920]
    % Smooth endpoint profile, with a bounded length of motion before zero.
    t=linspace(0,1,101);
    displacement=distance*(10*t.^3-15*t.^4+6*t.^5);
    velocity=distance*(30*t.^2-60*t.^3+30*t.^4);
    assert(all(diff(displacement)>=0)&&displacement(end)==distance&&velocity(end)==0);
end
stamps=[1010 1030 1050 1070];
rpm=[0 0 0 0];
assert(handoff(1080,1000,stamps,rpm,15,15,15,15,1,1,2,1.5));
assert(~handoff(1080,1000,stamps,rpm,15,7,15,15,1,1,0,0));
assert(~handoff(1080,1000,stamps,rpm,15,15,15,7,1,1,0,0));
assert(~handoff(1080,1000,stamps,rpm,15,15,7,15,1,1,0,0));
assert(~handoff(1080,1000,stamps,rpm,14,15,15,15,1,1,0,0));
assert(~handoff(1080,1000,[1000 stamps(2:4)],rpm,15,15,15,15,1,1,0,0));
assert(~handoff(1141,1000,stamps,rpm,15,15,15,15,1,1,0,0));
assert(~handoff(1080,1000,stamps,[0 0 1 0],15,15,15,15,1,1,0,0));
assert(~handoff(1080,1000,stamps,rpm,15,15,15,15,0,1,0,0));
assert(~handoff(1080,1000,stamps,rpm,15,15,15,15,1,0,0,0));
assert(~handoff(1080,1000,stamps,rpm,15,15,15,15,1,1,2.01,0));
assert(~handoff(1080,1000,stamps,rpm,15,15,15,15,1,1,0,1.51));
% The next slot is pure yaw using the new target directly, even with old yaw residual.
for measured=[86 88 94]
    wheel=[-1 1 -1 1]*2.43*(0-measured);
    assert(all(abs(wheel)==abs(wheel(1))) && sum(wheel)==0 && wheel(1)>0);
end
fprintf('MATLAB %s: 23 straight-to-spin checks passed.\n',version)

function y=zero_request(internalTurn,completed,distance)
y=internalTurn && completed && distance<=5;
end

function y=handoff(now,anchor,stamps,rpm,expected,ack,tx,position,poseFresh,headingFresh,v,omega)
y=expected==15 && ack==15 && tx==15 && position==15 && poseFresh && headingFresh && ...
    all(stamps>anchor & now-stamps<=130) && all(rpm==0) && v<=2 && abs(omega)<=1.5;
end
