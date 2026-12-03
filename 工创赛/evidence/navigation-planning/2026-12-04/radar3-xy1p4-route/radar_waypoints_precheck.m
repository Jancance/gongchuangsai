
% White-zone checks use the nominal rectangular body, 5 mm position reserve,
% one degree heading envelope, and the full spin radius where yaw is changing.
white = [0 910 150 1490; 910 2250 1490 2400];
hx=141.5; hy=127.0;
turnRadius=hypot(hx,hy)+5;
cardinal=max(hx*cosd(1)+hy*sind(1),hy*cosd(1)+hx*sind(1))+5;
xy = points(0:24);
assert(isequal(xy([1 5 11 15 21 23 25],:), [350 240;2160 240;350 1200;2160 1200;350 2050;1200 2050;2160 2050]));
edgeCount=0; cornerCount=0; minEdge=Inf; minCorner=Inf;
for i=1:25
    for j=i+1:25
        if any(xy(i,:)==xy(j,:))
            path=line_samples(xy(i,:),xy(j,:));
            clearance=white_clear(path,cardinal,white);
            assert(clearance>0);
            minEdge=min(minEdge,clearance);
            edgeCount=edgeCount+1;
        end
    end
    for j=1:25
        for k=1:25
            da=xy(i,:)-xy(j,:); db=xy(k,:)-xy(i,:);
            if nnz(da)==1 && nnz(db)==1 && dot(da,db)==0
                path=blend(xy(j,:),xy(i,:),xy(k,:));
                clearance=white_clear(path,cardinal,white);
                assert(clearance>0);
                minCorner=min(minCorner,clearance);
                cornerCount=cornerCount+1;
            end
        end
    end
end
cornerCells=[0 4 20 24];
clearance=white_clear(points(cornerCells),turnRadius,white);
assert(clearance>0 && all(all(points(cornerCells)>turnRadius)) && all(all(points(cornerCells)<2400-turnRadius)));
west=[150 150;350 240;350 2050];
assert(polyline_clear(west,cardinal,white)>0);
assert(polyline_clear(flipud(west),cardinal,white)>0);
assert(polyline_clear(west([1 3],:),cardinal,white)<0);
assert(white_clear(blend(west(1,:),west(2,:),west(3,:)),turnRadius,white)>0);
storage=[1190 2062;1190 2000;1200 1200;2120 1200];
coarse=[376.5 1200];
assert(white_clear(storage(1,:),turnRadius,white)<0);
assert(white_clear(storage(2,:),turnRadius,white)>0 && white_clear(coarse,turnRadius,white)>0);
assert(polyline_clear(storage,cardinal,white)>0);
assert(polyline_clear([2120 1200;2160 2050;350 2050;coarse],cardinal,white)>0);
fprintf('MATLAB %s\n',version);
fprintf('%d aligned waypoint edges, %d perpendicular quintic blends and 10 approach/turn/parking reference checks passed.\n',edgeCount,cornerCount);
fprintf('Minimum nominal white clearance [edge, blend, map-corner rotation] = [%.3f, %.3f, %.3f] mm with the stated reserves.\n',minEdge,minCorner,clearance);
fprintf('Baseline storage turn modeled white clearance %.3f mm; retreat turn %.3f mm.\n',white_clear(storage(1,:),turnRadius,white),white_clear(storage(2,:),turnRadius,white));

function xy=points(ids)
    x=[350 720 1200 1680 2160];
    y=[240 720 1200 1680 2050];
    row=floor(ids/5);
    col=mod(ids,5);
    col(mod(row,2)==1)=4-col(mod(row,2)==1);
    px=x(col+1); py=y(row+1);
    xy=[px(:),py(:)];
end

function path=line_samples(a,b)
    t=linspace(0,1,501)';
    path=a+(b-a).*t;
end

function path=blend(a,b,c)
    lenA=norm(b-a); lenB=norm(c-b);
    incoming=(b-a)/lenA; outgoing=(c-b)/lenB;
    trim=min(160,.4*min(lenA,lenB));
    control=[b-(trim*[3;2;1]/3).*incoming; b+(trim*[1;2;3]/3).*outgoing];
    t=linspace(0,1,501)';
    weights=[(1-t).^5,5*t.*(1-t).^4,10*t.^2.*(1-t).^3,10*t.^3.*(1-t).^2,5*t.^4.*(1-t),t.^5];
    path=weights*control;
end

function m=polyline_clear(route,extent,boxes)
    m=Inf;
    for k=1:size(route,1)-1
        m=min(m,white_clear(line_samples(route(k,:),route(k+1,:)),extent,boxes));
    end
end

function m=white_clear(p,r,boxes)
    m=Inf;
    for k=1:size(boxes,1)
        b=boxes(k,:);
        d=[b(1)-p(:,1), b(2)-p(:,2), p(:,1)-b(3), p(:,2)-b(4)]-r;
        m=min(m,min(max(d,[],2)));
    end
end

