function v_cmd = trajectory_tracker( ...
    pose, ...
    xd, yd, thetad, ...
    dxd, dyd, dthetad, ...
    R )

% Persistent integrators
persistent exi eyi
if isempty(exi)
    exi = 0;
    eyi = 0;
end

x     = pose(1);
y     = pose(2);
theta = pose(3);

%% Gains
Kx     = R.traj.Kx;
Ky     = R.traj.Ky;
Ktheta = R.traj.Ktheta;
Ki     = R.traj.Ki;
Imax   = R.traj.Imax;

dt = R.control.dt;

%% World-frame error
ex = xd - x;
ey = yd - y;
etheta = wrapToPi(thetad - theta);

%% World → body rotation
Rwb = [ cos(theta)  sin(theta);
       -sin(theta)  cos(theta) ];

e_body = Rwb * [ex; ey];
exb = e_body(1);
eyb = e_body(2);

%% Integral update (clamped)
exi = exi + exb * dt;
eyi = eyi + eyb * dt;

exi = min(max(exi, -Imax), Imax);
eyi = min(max(eyi, -Imax), Imax);

%% Feedforward velocity (world → body)
vd_world = [dxd; dyd];
vd_body  = Rwb * vd_world;

vxff = vd_body(1);
vyff = vd_body(2);
wff  = dthetad;

%% Control law
vx_cmd = vxff + Kx*exb + Ki*exi;
vy_cmd = vyff + Ky*eyb + Ki*eyi;
w_cmd  = wff  + Ktheta*etheta;

%% Saturation
vx_cmd = min(max(vx_cmd, -R.limits.vx), R.limits.vx);
vy_cmd = min(max(vy_cmd, -R.limits.vy), R.limits.vy);
w_cmd  = min(max(w_cmd,  -R.limits.w),  R.limits.w);

v_cmd = [vx_cmd; vy_cmd; w_cmd];

end
