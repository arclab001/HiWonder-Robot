function counts = encoder_quantize(omega, dt, R)
% Simulates incremental encoder counts

CPR = R.encoder.CPR_wheel;

counts_real = omega * dt / (2*pi) * CPR;
counts = round(counts_real);   % quantization happens here
end
