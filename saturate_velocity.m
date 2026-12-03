function omega_out = saturate_velocity(omega_in, R)
%SATURATE_VELOCITY Limits wheel angular velocities safely

omega_max = R.wheel.maxRadPerSec;

max_cmd = max(abs(omega_in));

if max_cmd <= omega_max
    omega_out = omega_in;
else
    scale = omega_max / max_cmd;
    omega_out = omega_in * scale;
end

end