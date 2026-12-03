function omega_next = motor_model(omega, u, R)

% Simple first-order motor model
tau = 0.15;                  % motor time constant (s)
omega_max = R.wheel.maxRadPerSec;

% Saturate PWM
u = max(min(u, 1), -1);

% Desired speed from PWM
omega_cmd = u * omega_max;

% First-order response
omega_next = omega + (omega_cmd - omega) * (R.control.dt / tau);

end
