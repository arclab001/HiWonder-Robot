function omega = mecanum_inverse_kinematics(vx, vy, wz, R)

r = R.wheel.radius;
L = R.geom.L;

T = (1/r) * [
    1  -1  -L;
    1   1   L;
    1   1  -L;
    1  -1   L
];

omega = T * [vx; vy; wz];

end
