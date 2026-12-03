function PID = wheel_pid_init(R)

PID.kp = [1; 1; 1; 1];
PID.ki = [0; 0; 0; 0];
PID.kd = [0; 0; 0; 0];

PID.integral = zeros(4,1);
PID.prevError = zeros(4,1);

PID.u_min = -1;   % normalized PWM
PID.u_max =  1;

end