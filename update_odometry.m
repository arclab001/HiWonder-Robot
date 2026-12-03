function pose = update_odometry(pose, v_body, theta_imu, dt)

vx = v_body(1);
vy = v_body(2);

theta = theta_imu;   % IMU OWNS yaw

Rwb = [ cos(theta) -sin(theta);
        sin(theta)  cos(theta) ];

v_world = Rwb * [vx; vy];

pose(1) = pose(1) + v_world(1) * dt;
pose(2) = pose(2) + v_world(2) * dt;
pose(3) = theta;

end
