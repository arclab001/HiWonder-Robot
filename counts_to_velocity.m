function omega_hat = counts_to_velocity(counts, dt, R)
% COUNTS_TO_VELOCITY Reconstruct wheel speed from encoder counts

    CPR = R.encoder.CPR_wheel;

    % revolutions per second
    revs_per_sec = counts / CPR / dt;

    % rad/s
    omega_hat = revs_per_sec * 2*pi;
end
