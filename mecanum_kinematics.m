function K = mecanum_kinematics(R)

% MECANUM_KINEMATICS Builds FK and IK matrices
    r = R.wheel.radius;
    L = R.geom.L;

    K.IK = (1/r) * [
        1  -1  -L; % FL
        1   1   L; % FR
        1   1  -L; % RL
        1  -1   L  % RR
    ];

    K.FK = pinv(K.IK);
end
