function terminal_transition_precheck
% State 0 enters capture, 1 waits for explicit zero evidence, 2 yaw, 3 XY.
assert(advance(0,true,true,true)==1);
assert(advance(0,true,true,false)==1);
assert(advance(1,true,false,false)==1);
assert(advance(1,true,true,false)==2);
assert(advance(1,true,true,true)==3);
assert(advance(2,true,false,false)==2);
assert(advance(2,true,true,true)==1);
assert(advance(3,true,true,false)==1);
assert(advance(3,true,false,true)==3);
assert(advance(2,false,true,true)==1);
assert(advance(3,false,true,true)==1);
w=[1001 1021 1041 1061];
assert(verified(w,zeros(1,4),1000,1131,1005,1006,1007,2,1.5));
assert(~verified(w,[1 -1 1 -1],1000,1131,1005,1006,1007,0,0));
assert(~verified(w,zeros(1,4),1001,1131,1005,1006,1007,0,0));
assert(~verified(w,zeros(1,4),1000,1132,1005,1006,1007,0,0));
assert(~verified(w,zeros(1,4),1000,1131,1000,1006,1007,0,0));
assert(~verified(w,zeros(1,4),1000,1131,1005,1006,1000,0,0));
assert(~verified(w,zeros(1,4),1000,1131,1005,1006,1007,2.01,0));
assert(~verified(w,zeros(1,4),1000,1131,1005,1006,1007,0,1.51));
fprintf('MATLAB %s: 19 station trim transition assertions passed.\n',version)
end
function s=advance(s,fresh,zero,heading)
if s==0 || ((s==2 || s==3) && ~fresh) || (s==2 && heading) || (s==3 && ~heading)
    s=1;
elseif s==1 && fresh && zero
    s=2+heading;
end
end
function ok=verified(samples,rpm,ack,now,pose,angle,rate,v,omega)
ok=all(samples>ack & now-samples<=130 & rpm==0) && min([pose angle rate])>ack && v<=2 && abs(omega)<=1.5;
end
