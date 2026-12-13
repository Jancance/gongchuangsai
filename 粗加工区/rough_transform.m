function out=rough_transform(points,fromPose,toPose,geometry)
% points: rows [yaw_deg, extension_mm, actual_depth_pulses].
% Poses: [right_mm, forward_mm, ccw_deg] of actual middle ring relative
% to nominal, resolved in the arm base frame at a fixed observation pose.
% geometry: [radial_zero_mm, forward_yaw_deg, yaw_sign, center_right_mm, center_forward_mm]
% Calibrated radial tool only. No implicit geometry or O31 sign assumption.
validateattributes(points,{'numeric'},{'size',[3 3],'real','finite'});
validateattributes(geometry,{'numeric'},{'size',[1 5],'real','finite'});
validateattributes(fromPose,{'numeric'},{'size',[1 3],'real','finite'});
validateattributes(toPose,{'numeric'},{'size',[1 3],'real','finite'});
assert(geometry(1)>0 && abs(geometry(3))==1);
a=(points(:,1)-geometry(2))*geometry(3);
xy=[-sind(a),cosd(a)].*(geometry(1)+points(:,2));
theta=toPose(3)-fromPose(3);
rot=[cosd(theta) -sind(theta);sind(theta) cosd(theta)];
center=geometry(4:5);
xy=(xy-center-fromPose(1:2))*rot'+center+toPose(1:2);
yaw=geometry(2)+geometry(3)*atan2d(-xy(:,1),xy(:,2));
yaw=yaw+360*round((points(:,1)-yaw)/360);
out=[yaw,hypot(xy(:,1),xy(:,2))-geometry(1),points(:,3)];
assert(all(out(:,1)>=0 & out(:,1)<=270 & out(:,2)>=-1e-8 & out(:,2)<=170 & out(:,3)>=3200 & out(:,3)<=82000),'Target outside travel');
out(:,2)=max(0,out(:,2));
end
