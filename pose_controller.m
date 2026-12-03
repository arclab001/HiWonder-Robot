function v_cmd = pose_controller(e, R)

Kp = diag([
    R.control.pose.kx;
    R.control.pose.ky;
    R.control.pose.ktheta
]);

v_cmd = Kp * e;

% Optional saturation
v_cmd(1:2) = max(min(v_cmd(1:2), 0.6), -0.6);  % m/s
v_cmd(3)   = max(min(v_cmd(3), 2.0), -2.0);    % rad/s

end
