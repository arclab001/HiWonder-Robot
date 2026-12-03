function u_out = apply_deadzone(u_in, R)
% Applies symmetric deadzone and rescales output

dz = R.actuator.pwmDeadzone;
u_max = R.actuator.pwmMax;

u_out = zeros(size(u_in));

for i = 1:length(u_in)
    if abs(u_in(i)) < 1e-6
        u_out(i) = 0;

    elseif abs(u_in(i)) < dz
        u_out(i) = dz * sign(u_in(i));

    else
        % Rescale remaining range to preserve control authority
        u_out(i) = sign(u_in(i)) * ...
            (dz + (abs(u_in(i)) - dz) * (u_max - dz) / (u_max - dz));
    end
end
end
