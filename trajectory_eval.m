function [x, y, theta, dx, dy, dtheta] = trajectory_eval(traj, t)

% Clamp time so MATLAB doesn't get creative
t = min(max(t, traj.t0), traj.tf);

switch traj.type

%% ---- STRAIGHT LINE (your old friend) ----
case 'line'

    x     = traj.x0  + traj.vx * t;
    y     = traj.y0  + traj.vy * t;
    theta = traj.th0 + traj.w  * t;

    dx     = traj.vx;
    dy     = traj.vy;
    dtheta = traj.w;

%% ---- CIRCLE ----
case 'circle'

    % Parametric circle centered at (xc, yc)
    x = traj.xc + traj.R * cos(traj.w * t);
    y = traj.yc + traj.R * sin(traj.w * t);

    dx = -traj.R * traj.w * sin(traj.w * t);
    dy =  traj.R * traj.w * cos(traj.w * t);

    % Heading tangent to path
    theta = atan2(dy, dx);
    dtheta = traj.w;

%% ---- S-CURVE (two half circles glued together) ----
case 's'

    if t < traj.tf/2
        % first bend
        x = traj.xc1 + traj.R * cos(traj.w * t);
        y = traj.yc1 + traj.R * sin(traj.w * t);

        dx = -traj.R * traj.w * sin(traj.w * t);
        dy =  traj.R * traj.w * cos(traj.w * t);
    else
        % second bend, opposite curvature
        tt = t - traj.tf/2;

        x = traj.xc2 + traj.R * cos(-traj.w * tt);
        y = traj.yc2 + traj.R * sin(-traj.w * tt);

        dx =  traj.R * traj.w * sin(-traj.w * tt);
        dy = -traj.R * traj.w * cos(-traj.w * tt);
    end

    theta = atan2(dy, dx);
    dtheta = traj.w;

otherwise
    error('Unknown trajectory type. MATLAB needs clearer life choices.');

end
end
