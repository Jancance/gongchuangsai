% Mode convention: 0 = outside the candidate station flow, 1 = zero all axes,
% 2 = pure yaw, 3 = bounded XY-only / original terminal completion.
check(true,true,true,2.32,-1.10,10,1);
check(true,true,true,2.32,-1.10,2,2);
check(true,true,true,-2.32,1.10,2,2);
check(true,true,true,1,1.5,0,3);
check(true,true,true,-1,-1.5,2.01,3);
check(true,true,true,1.0001,0,0,2);
check(true,true,true,0.7,1.5001,0,2);
check(true,true,true,0.7,-1.5001,2.01,1);
check(true,true,false,2.32,0,0,0);
check(false,true,true,2.32,0,0,0);
check(true,false,true,2.32,0,0,0);
assert(station_mode(true,true,true,1.2,0,12)==1 && ...
       station_mode(true,true,true,1.2,0,0)==2 && ...
       station_mode(true,true,true,0.8,0,0)==3 && ...
       station_mode(true,true,true,1.2,0,12)==1);
assert(abs(2.43*2.32-5.6376)<1e-7);
assert(min(1.4*40,30)==30);
assert(arrives(2.5,1,true) && ~arrives(2.5001,1,true));
assert(~arrives(2.5,1.0001,true) && ~arrives(2.5,1,false));
% Stop classification applies only to the isolated chassis target, and only
% once the backend has genuinely latched FAULT and is no longer active.
assert(isequal(guard(true,false,10,2,2,true,true),[false,false]));
assert(isequal(guard(true,false,10,2,2,false,true),[false,false]));
assert(isequal(guard(true,true,6,0,0,true,true),[true,true]));
assert(isequal(guard(true,false,9,1,0,false,true),[true,true]));
assert(isequal(guard(true,false,10,2,0,false,true),[true,true]));
assert(isequal(guard(false,false,10,2,2,false,true),[true,true]));
assert(isequal(guard(true,false,0,0,0,false,true),[true,true]));
assert(~feeds(32,0,true) && ~feeds(0,1,true) && ~feeds(0,0,false));
assert(feeds(0,0,true));
fprintf('MATLAB %s: 25 terminal correction and shutdown assertions passed.\n',version)

function check(station,atEnd,fresh,err,rate,v,want)
assert(station_mode(station,atEnd,fresh,err,rate,v)==want);
end
function m=station_mode(station,atEnd,fresh,err,rate,v)
m=0;
if station && atEnd && fresh
    if abs(err)<=1 && abs(rate)<=1.5
        m=3;
    elseif v<=2
        m=2;
    else
        m=1;
    end
end
end
function ok=arrives(xy,err,stop)
ok=xy<=2.5 && abs(err)<=1 && stop;
end
function pair=guard(candidate,active,state,result,cause,wheelVM,armVM)
intentional=candidate && ~active && state==10 && result==2 && cause~=0;
power=(wheelVM||armVM)&&~intentional;
pair=[power,power];
end
function ok=feeds(safety,rtos,tasks)
ok=safety==0 && rtos==0 && tasks;
end
