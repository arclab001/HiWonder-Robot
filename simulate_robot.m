%% SIMULATE_ROBOT
% Full closed-loop simulation of a 4WD mecanum robot
% - Encoder quantization
% - Wheel velocity control
% - Body velocity control
% - Odometry
% - IMU yaw fusion
% - World-frame trajectory tracking

clear; clc;

%% --- Initialization ---
R   = robot_params();
K   = mecanum_kinematics(R);
PID = wheel_pid_init(R);

dt = R.control.dt;

omega = zeros(4,1);      % true wheel speeds [rad/s]
pose  = [0; 0; 0];       % [x; y; theta]

N = 600;

% Logs
v_est_log        = zeros(3, N);
pose_log         = zeros(3, N);
omega_log        = zeros(4, N);
theta_true_log   = zeros(1, N);
theta_imu_log    = zeros(1, N);
theta_fused_log  = zeros(1, N);
cte_log          = zeros(1, N);

xd_log           = zeros(1, N);
yd_log           = zeros(1, N);
thetad_log       = zeros(1, N);

%% --- TRAJECTORY DEFINITION ---

% ===== CIRCULAR TRAJECTORY =====
traj.type = 'circle';

traj.t0 = 0;
traj.tf = (N-1)*dt;

traj.R = 0.6;        % radius (m)
traj.w = 0.4;        % angular rate (rad/s)

% center chosen so robot starts on the circle
traj.xc = 0.6;
traj.yc = 0;

% --- (Uncomment to test S-curve instead) ---
% traj.type = 's';
% traj.R = 0.5;
% traj.w = 0.5;
% traj.xc1 = 0.5;  traj.yc1 = 0;
% traj.xc2 = 1.5;  traj.yc2 = 0;

%% --- Simulation Loop ---
for k = 1:N

    %% 1. Encoder measurement
    counts     = encoder_model(omega, dt, R);
    omega_meas = counts_to_velocity(counts, dt, R);

    %% 2. Body velocity estimation
    v_est = K.FK * omega_meas;
    wz_wheel = v_est(3);

    % Log
    v_est_log(:,k) = v_est;
    pose_log(:,k)  = pose;
    omega_log(:,k) = omega;

    %% 3. Trajectory reference (world frame)
    t = (k-1)*dt;
    [xd, yd, thetad, dxd, dyd, dthetad] = trajectory_eval(traj, t);

    %% 4. Trajectory tracking controller
    v_cmd = trajectory_tracker( ...
        pose, ...
        xd, yd, thetad, ...
        dxd, dyd, dthetad, ...
        R );


    if k==5
        disp('At step 5:')
        disp('v_cmd:'); disp(v_cmd)
        disp('omega_ref:'); disp(omega_ref)
        disp('omega_meas:'); disp(omega_meas)
        disp('v_est:'); disp(v_est)
    end

    %% 5. Body-frame velocity control
    v_ref = body_velocity_controller(v_cmd, v_est, R);
    %v_ref = v_cmd;

    %% 6. Inverse kinematics (body → wheels)
    omega_ref = K.IK * v_ref;

    %% 7. Wheel velocity control
    [u, PID] = wheel_velocity_controller(omega_ref, omega_meas, PID, R);

    %% 8. Motor dynamics
    omega = motor_model(omega, u, R);

    %% 9. Odometry + IMU yaw fusion
    theta_true = pose(3);
    theta_imu  = imu_model(theta_true, R);

    theta_fused = yaw_fusion(pose(3), wz_wheel, theta_imu, R);
    pose = update_odometry(pose, v_est, theta_fused, dt);

    %% 10. Logging
    theta_true_log(k)  = theta_true;
    theta_imu_log(k)   = theta_imu;
    theta_fused_log(k) = theta_fused;

    xd_log(k)      = xd;
    yd_log(k)      = yd;
    thetad_log(k)  = thetad;

    %% Cross-Track Error
    cte_log(k) = norm([xd - pose(1); yd - pose(2)]);

end

%% --- Time Vector ---
t = (0:N-1) * dt;

%% --- Body Velocity Plots ---
figure('Name','Body Velocities','Color','w')

subplot(3,1,1)
plot(t, v_est_log(1,:), 'LineWidth', 2)
ylabel('v_x (m/s)')
grid on

subplot(3,1,2)
plot(t, v_est_log(2,:), 'LineWidth', 2)
ylabel('v_y (m/s)')
grid on

subplot(3,1,3)
plot(t, v_est_log(3,:), 'LineWidth', 2)
ylabel('\omega_z (rad/s)')
xlabel('Time (s)')
grid on

%% --- Reference vs Actual Trajectory ---
figure('Name','Trajectory Tracking','Color','w')
plot(xd_log, yd_log, 'k--', 'LineWidth', 2); hold on
plot(pose_log(1,:), pose_log(2,:), 'b', 'LineWidth', 2)
axis equal; grid on
legend('Reference','Actual')
title(['Trajectory: ' traj.type])

%% --- Cross-Track Error ---
figure('Name','Cross Track Error','Color','w')
plot(t, cte_log, 'LineWidth',2)
grid on
xlabel('Time (s)')
ylabel('Error (m)')
title('Cross-Track Error')

%% --- IMU Yaw Plot ---
figure('Name','Yaw Estimation','Color','w')
plot(t, theta_true_log, 'k', 'LineWidth', 2); hold on
plot(t, theta_imu_log,  'r--')
plot(t, theta_fused_log,'b','LineWidth',1.5)
grid on
legend('True','IMU','Fused')
title('Yaw Estimation Comparison')

%% --- 2D Trajectory Plot ---
figure('Name','2D Robot Trajectory','Color','w')   
plot(pose_log(1,:), pose_log(2,:), 'b-', 'LineWidth', 2); hold on
plot(pose_log(1,1),   pose_log(2,1),   'go', 'MarkerSize', 8,  'LineWidth', 2)
plot(pose_log(1,end), pose_log(2,end), 'rx', 'MarkerSize', 10, 'LineWidth', 2)
grid on
axis equal
xlabel('x (m)')
ylabel('y (m)')
title('Robot Trajectory')
legend('Path','Start','End')

%% --- Wheel Speeds ---
figure('Name','Wheel Speeds','Color','w')
plot(t, omega_log', 'LineWidth', 2)
grid on
xlabel('Time (s)')
ylabel('Wheel speed (rad/s)')
legend('FL','FR','RL','RR')
title('Wheel Speeds')

%% --- Final State ---
disp('Final wheel speeds (rad/s):')
disp(omega)

disp('Final body velocity [vx vy wz]:')
disp(K.FK * omega)

disp('Final pose [x y theta]:')
disp(pose.')
