function theta_hat = yaw_fusion(theta_prev, wz_wheel, theta_imu, R)
% Complementary filter for yaw

alpha = R.estimator.yawAlpha;   % e.g. 0.98
dt    = R.control.dt;

% Prediction from wheels
theta_pred = theta_prev + wz_wheel * dt;

% Correction from IMU
theta_hat = alpha * theta_pred + (1 - alpha) * theta_imu;
end
