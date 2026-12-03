function e = pose_error(pose, pose_des)
% Computes pose error in robot body frame

x = pose(1); y = pose(2); theta = pose(3);
xd = pose_des(1); yd = pose_des(2); thetad = pose_des(3);

dx = xd - x;
dy = yd - y;

R = [ cos(theta)  sin(theta);
     -sin(theta)  cos(theta)];

e_xy = R * [dx; dy];

e = [
    e_xy(1);
    e_xy(2);
    wrapToPi(thetad - theta)
];
end
