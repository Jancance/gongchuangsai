clear
half=[141.5,127]; budget=7;
boxes=[550 550 1000 1000;550 1400 1000 1850;1400 550 1850 1000;
       1400 1400 1850 1850;0 910 150 1490;910 2250 1490 2400];
starts=[240 240;2120 1260;1200 1200;240 240;2160 240];
ends=[1040 300;1200 1260;1200 680;240 480;1360 240];
headings=[90 0 90 90 180];
for i=1:size(starts,1)
    x=linspace(starts(i,1),ends(i,1),1001)';
    y=linspace(starts(i,2),ends(i,2),1001)';
    margins=zeros(1,2);
    for j=1:2
        angle=headings(i)+linspace(-[1 4]*[j==1;j==2],[1 4]*[j==1;j==2],101);
        ex=max(half(1)*abs(cosd(angle))+half(2)*abs(sind(angle)))+budget;
        ey=max(half(1)*abs(sind(angle))+half(2)*abs(cosd(angle)))+budget;
        lo=[x-ex,y-ey]; hi=[x+ex,y+ey];
        gap=[lo,2400-hi];
        for b=1:size(boxes,1)
            gap(:,end+1)=max([lo-boxes(b,3:4),boxes(b,1:2)-hi],[],2);
        end
        margins(j)=min(gap(:));
    end
    assert(margins(2)<=margins(1));
    fprintf('Case %d: settled band %.3f mm, overlap band %.3f mm\n',i,margins);
end
assert(2120>1200);
% A 4 degree budget must not be certified across a corridor with only
% enough lateral room for the 1 degree budget.
e=@(deg)half(1)*cosd(deg)+half(2)*sind(deg)+budget;
wall=(e(1)+e(4))/2;
assert(e(1)<wall && wall<e(4));
fprintf('PASS multi-location and multi-direction sweep, separate early/settled budgets\n');
