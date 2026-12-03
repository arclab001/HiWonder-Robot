function omega_out = limit_acceleration(omega_cmd, omega_prev, R)

dt = R.control.dt;
alpha_max = R.actuator.maxWheelAccel;

domega_max = alpha_max * dt;

domega = omega_cmd - omega_prev;

% Clamp acceleration
domega = min(max(domega, -domega_max), domega_max);

omega_out = omega_prev + domega;

end
