-function omega_hat = encoder_velocity_estimator(counts_buffer, dt, R)
% counts_buffer: vector of past encoder deltas

CPR = R.encoder.CPR_wheel;
N = length(counts_buffer);

total_counts = sum(counts_buffer);
total_time = N * dt;

omega_hat = (total_counts / CPR) * 2*pi / total_time;
end
