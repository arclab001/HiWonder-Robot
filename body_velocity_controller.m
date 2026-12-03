function v_ref = body_velocity_controller(v_cmd, v_est, R)
% Closed-loop body velocity controller

Kv = diag([ ...
    R.control.bodyKp.vx, ...
    R.control.bodyKp.vy, ...
    R.control.bodyKp.wz ]);

e = v_cmd - v_est;

v_ref = v_cmd + Kv * e;

% Saturation
v_ref(1) = max(min(v_ref(1), R.control.vMax), -R.control.vMax);
v_ref(2) = max(min(v_ref(2), R.control.vMax), -R.control.vMax);
v_ref(3) = max(min(v_ref(3), R.control.wMax), -R.control.wMax);
end
