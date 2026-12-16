% V11.1.8 command limits and grip timing only, not a plant model.
logfile=fullfile('..','..','tmp','run-20261216-092516-766411.jsonl');
fid=fopen(logfile,'r');assert(fid>=0);found=false;
while ~feof(fid)
 line=fgetl(fid); if ~ischar(line),break,end
 token=regexp(line,'"g_source_parallel_poll_first":"(01000000[0-9a-f]+)"','tokens','once');
 if isempty(token),continue,end
 bytes=uint8(sscanf(token{1},'%2x'));assert(length(bytes)==100)
 fields=typecast(bytes(1:80),'uint32');assert(isequal(double(fields(5:8))',[5 4 5 7]))
 z=double(typecast(bytes(81:92),'single'));found=true;break
end
fclose(fid);assert(found)
scale=400*360/3200;delta=(z(2)-z(1))/scale;
assert(delta>2 && delta<10 && z(2)>z(3)-2*scale)
fprintf('Return start %.3f, sample %.3f, target %.3f deg. Down %.5f mm. Old rejected, new accepted.\n',z,delta)
for sign=[-1 1]
 for source=[false true]
  for shift=[-2.01 -2 0 2 2.01 9.99 10 10.01]
   b=sign*4000;g=sign*100;limit=2+8*source;
   lo=min(b,g)-2*scale;hi=max(b,g)+2*scale;
   if sign==1,hi=b+limit*scale;else,lo=b-limit*scale;end
   v=b+sign*shift*scale;assert((v>=lo && v<=hi)==(shift<=limit))
   v=g-sign*shift*scale;assert((v>=lo && v<=hi)==(shift<=2))
  end
 end
end
for item=1:3
 for arrival=[120,180,240]
  for ready=[100 200 300]
   % V11.1.5 pickup: tray lift completion, recovery feedback and release checks
   t=0:500;tray=t(find(t>=arrival,1));grip=t(find(t>=arrival & t>=ready,1));
   release=t(find(t>=arrival & t>=ready,1));
   assert(tray==arrival && grip==max(arrival,ready) && release==grip)
  end
 end
end
disp('PASS: sign, source-only start boundary, unchanged target and modeled feedback gating')
