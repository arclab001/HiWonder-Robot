function [u, PID] = wheel_velocity_controller(omega_ref, omega_meas, PID, R)

dt = R.control.dt;

error = omega_ref - omega_meas;

% Proportional
P = PID.kp .* error;

% Derivative (optional, keep zero for now)
D = PID.kd .* (error - PID.prevError) / dt;

% --- Tentative control (no integral yet)
u_unsat = P + PID.integral + D;

% Saturation
u_sat = min(max(u_unsat, PID.u_min), PID.u_max);

% Anti-windup condition
for i = 1:4
    % Integrate only if:
    % 1) Not saturated, OR
    % 2) Error would reduce saturation
    if abs(u_unsat(i)) < PID.u_max || ...
       sign(error(i)) ~= sign(u_unsat(i))
        PID.integral(i) = PID.integral(i) + PID.ki(i) * error(i) * dt;
    end
end

% Clamp integrator
PID.integral = min(max(PID.integral, -R.control.integratorLimit), ...
                   R.control.integratorLimit);

% Final command
u = P + PID.integral + D;
u = min(max(u, PID.u_min), PID.u_max);

PID.prevError = error;

end
