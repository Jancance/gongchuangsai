% 0x04 alone may recover on the next real status reply. 0x08 trips immediately.
check(5,1,320,true,false);
check(1,5,320,true,false);
check(5,5,320,true,true);
check(5,5,640,true,true);
check(5,5,651,true,false);
check(5,5,0,true,false);
check(5,5,320,false,false);
check(9,1,320,true,true);
check(13,1,0,false,true);
check(1,5,650,true,false);
check(7,3,320,true,false);
check(7,7,320,true,true);
check(9,0,0,false,true);
assert(bitand(uint32(4),uint32(12))~=0, 'Baseline trips first 0x04');
assert(bitand(uint32(0),uint32(9))~=1, 'Loss of enable still invalid');
fprintf('MATLAB %s, 15 stall/enable cases passed.\n',version);

function check(flags,previous,age,havePrevious,expected)
flags=uint32(flags); previous=uint32(previous);
fault=bitand(flags,8)~=0 || ...
    (havePrevious && age>0 && age<=650 && bitand(bitand(flags,previous),4)~=0);
assert(fault==expected);
end
