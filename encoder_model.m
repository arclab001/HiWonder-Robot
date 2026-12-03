function counts = encoder_model(omega, dt, R)
% omega: wheel angular velocity [rad/s]
% dt: timestep [s]

CPR = R.encoder.CPR_wheel;

% Convert rad/s → revolutions in dt
revs = omega * dt / (2*pi);

% Ideal counts
counts_ideal = revs * CPR;

% Quantization (real encoders are integers)
counts = round(counts_ideal);
end
