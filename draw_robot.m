function draw_robot(pose, R, color)
% pose = [x; y; theta]

x = pose(1);
y = pose(2);
theta = pose(3);

L = R.geom.length;
W = R.geom.width;

% Rectangle in body frame
corners = [
    +L/2, +W/2;
    +L/2, -W/2;
    -L/2, -W/2;
    -L/2, +W/2
]';

% Rotation
Rz = [
    cos(theta) -sin(theta);
    sin(theta)  cos(theta)
];

% Transform to world
corners_w = Rz * corners + [x; y];

% Close loop
corners_w(:,5) = corners_w(:,1);

plot(corners_w(1,:), corners_w(2,:), color, 'LineWidth', 2)
end
