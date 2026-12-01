% Deterministic precheck of the proposed motion and QR handoffs.
run_count = 0;
for zone = 1:2
    for y = 147.5:0.25:152.5
        for yaw = -2:0.25:2
            % Compare the same 283 x 254 mm body, 5 mm position uncertainty,
            % and 1 degree heading uncertainty used at final arrival.
            fx = 150 + 2100*(zone == 1);
            accepted = inside(zone, fx, y, yaw, 5);
            if inside(zone, fx, y, yaw, 5.5)
                for drift = [-0.5 0.5]
                    assert(inside(zone, fx, y+drift, yaw, 5));
                end
            end
            if ~accepted
                % Center/heading correction is toward the original park pose.
                corrected = false;
                lineY = y; angle = yaw;
                for step = 1:80
                    lineY = lineY + 0.08*2*(150-lineY);
                    angle = angle - 0.08*2.43*angle;
                    if inside(zone,fx,lineY,angle,5)
                        corrected = true; break
                    end
                end
                assert(corrected);
            end
            run_count = run_count+1;
        end
    end
    assert(~inside(zone,150+2100*(zone==1),150,1,5));
    assert(inside(zone,150+2100*(zone==1),150,0.55,5));
end

for direction = [-1 1]
    for firstError = [-3 -2 -1.3 0 1.3 2 3]
        for alignedError = [-3 -2 0 2 3]
            firstTarget = direction*90;
            nextTarget = direction*180;
            live = firstTarget-direction*firstError;
            carry = abs(firstError)<=2 && abs(alignedError)<=2;
            if carry
                assert(abs(nextTarget-live) >= 88 && abs(nextTarget-live) <= 92);
                % Existing wheel saturation shares available yaw headroom.
                for speed = [400 800 1600]
                    theta = deg2rad(live);
                    forward = cos(theta)*speed; lateral = -sin(theta)*speed;
                    wheel = [forward+lateral forward-lateral forward-lateral forward+lateral];
                    wheel = wheel*60/(pi*77);
                    yawRpm = deg2rad(2.43*(nextTarget-live))*209*60/(pi*77);
                    yawRpm = [-1 1 -1 1]*yawRpm;
                    scale = min([1 max(0,680-sign(yawRpm).*wheel)./abs(yawRpm)]);
                    assert(max(abs(wheel+scale*yawRpm))<=680+1e-9);
                end
            end
            run_count = run_count+1;
        end
    end
end

% Like the original stationary turn, a measured early arrival can use
% the normal handoff after half of nominal time. The rolling exit wins.
% The normal stationary handoff requires
% ordinary position/heading bounds, and measured quiet; early roll wins.
for live = [0.9 1.3 2.1]
    for odom = [0.9 1.3 2.1]
        for rate = [0 1.5 1.6]
            for linear = [0 2 2.1]
                roll = live<=1 && odom<=1 && rate<=1.5;
                settled = live<=2 && odom<=2 && rate<=1.5 && linear<=2;
                if (live==1.3 || odom==1.3) && live<=2 && odom<=2 && rate==0 && linear==0
                    assert(~roll && settled);
                end
                if odom==2.1 || live==2.1
                    assert(~roll && ~settled);
                end
                run_count = run_count+1;
            end
        end
    end
end

% Last inside and first outside sample bound the end of an open window.
% The crossing in X may precede the crossing in Y or heading.
for yStart = [300 350]
    p = [1420 yStart+10 0];
    for q = [1460 yStart+30 1;1425 yStart-10 0;1430 yStart+20 4].'
        low = [960 yStart -2]; high = [1440 480 2];
        a = [p-low high-p]; b = [q.'-low high-q.'];
        ratio = min(a(b<0)./(a(b<0)-b(b<0)));
        lastInside = floor(1000+80*ratio);
        assert(lastInside==1040);
        assert(1000<=1030 && 1030<=lastInside);
        assert(1050>lastInside);
        run_count = run_count+1;
    end
end
fprintf('competition handoff precheck: %d cases passed\n',run_count);

function ok = inside(zone,x,y,yaw,budget)
    angle = deg2rad(abs(yaw)+1);
    x = x-2100*(zone==1);
    ex = 127*cos(angle)+141.5*sin(angle)+budget;
    ey = 141.5*cos(angle)+127*sin(angle)+budget;
    ok = abs(yaw)<=2 && x>=ex && x<=300-ex && y>=ey && y<=300-ey;
end
