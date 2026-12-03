function theta_imu = imu_model(theta_true, R)
% IMU_MODEL Simulated yaw IMU with bias, noise, and drift

persistent bias drift

% Initialize once
if isempty(bias)
    bias  = R.imu.bias_init;     % initial bias (rad)
    drift = 0;                   % accumulated drift
end

dt = R.control.dt;

% --- Drift (random walk) ---
drift = drift + R.imu.drift_sigma * sqrt(dt) * randn;

% --- White noise ---
noise = R.imu.noise_sigma * randn;

% --- IMU output ---
theta_imu = theta_true + bias + drift + noise;
end
