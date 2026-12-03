function pose = pose_estimator(pose, v_body, dt)
% POSE_ESTIMATOR Integrates body-frame velocity into world-frame pose
%
% pose = [x; y; theta]
% v_body = [vx; vy; wz]

x = pose(1);
y = pose(2);
theta = pose(3);

vx = v_body(1);
vy = v_body(2);
wz = v_body(3);

% Body → world transform
x_dot =  vx*cos(theta) - vy*sin(theta);
y_dot =  vx*sin(theta) + vy*cos(theta);
theta_dot = wz;

% Integrate
pose(1) = x + x_dot * dt;
pose(2) = y + y_dot * dt;
pose(3) = theta + theta_dot * dt;

% Normalize heading
pose(3) = wrapToPi(pose(3));

end
