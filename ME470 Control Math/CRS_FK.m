function FK = CRS_FK(q, a, d)
% Solve the forwards kinematics problem for the CRS robot arm.
% OUTPUT:
% p: 6x1 column vector: end effector coordinates in frame 0 (all units of
% meters)
% INPUT:

% q: 6x1 column vector: joint coordinates (all units of radians)

a1 = a(1);
a2 = a(2); % filler vars
d1 = d(1);
d4 = d(2);
d6 = d(3);

a = [a1 a2 0 0 0 0];
al = [-sym(pi)/2 0 -sym(pi)/2 sym(pi)/2 -sym(pi)/2 0];
d = [d1 0 0 d4 0 d6];
t = [q(1) q(2)-sym(pi)/2 q(3) q(4) q(5) q(6)];

A1 = DH_HTM(a, al, d, t, 1); % H0_1
A2 = DH_HTM(a, al, d, t, 2); % H1_2
A3 = DH_HTM(a, al, d, t, 3); % H2_3
A4 = DH_HTM(a, al, d, t, 4); % H3_4
A5 = DH_HTM(a, al, d, t, 5); % H4_5
A6 = DH_HTM(a, al, d, t, 6); % H5_6

H0_1 = simplify(A1);
H0_2 = simplify(A1*A2);
H0_3 = simplify(A1*A2*A3);
H0_4 = simplify(A1*A2*A3*A4);
H0_5 = simplify(A1*A2*A3*A4*A5);
H0_6 = simplify(A1*A2*A3*A4*A5*A6);

% Points in the world frame (frame 0)
O0 = [0; 0; 0; 1];
O0_1 = H0_1*[0; 0; 0; 1]; % frame 1 origin w.r.t. world frame
O0_2 = H0_2*[0; 0; 0; 1]; % frame 2 origin w.r.t. world frame
O0_3 = H0_3*[0; 0; 0; 1]; % frame 3 origin w.r.t. world frame
O0_4 = H0_4*[0; 0; 0; 1];
O0_5 = H0_5*[0; 0; 0; 1];
O0_6 = H0_6*[0; 0; 0; 1];

P0 = O0_6; % End-effector position w.r.t world frame
% displacement in y dir (ref figure) P0 = H0_3*P3
% end effector rotation
R0_6 = H0_6(1:3,1:3);

% End-effector axes expressed in frame 0
x6 = R0_6(:,1);
y6 = R0_6(:,2);
z6 = R0_6(:,3);

% returning info
FK.q = q;

% Transformation matrices
FK.H0_1 = double(H0_1);
FK.H0_2 = double(H0_2);
FK.H0_3 = double(H0_3);
FK.H0_4 = double(H0_4);
FK.H0_5 = double(H0_5);
FK.H0_6 = double(H0_6);

% Joint origins
FK.O0 = double(O0(1:3));
FK.O0_1 = double(O0_1(1:3));
FK.O0_2 = double(O0_2(1:3));
FK.O0_3 = double(O0_3(1:3));
FK.O0_4 = double(O0_4(1:3));
FK.O0_5 = double(O0_5(1:3));
FK.O0_6 = double(O0_6(1:3));

% End-effector position
FK.P0 = double(H0_6(1:3,4));

% End-effector orientation
FK.R0_6 = double(H0_6(1:3,1:3));

% End-effector axes
FK.x6 = FK.R0_6(:,1);
FK.y6 = FK.R0_6(:,2);
FK.z6 = FK.R0_6(:,3);

% Robot points
FK.pts = [FK.O0, FK.O0_1, FK.O0_2, FK.O0_3, ...
          FK.O0_4, FK.O0_5, FK.O0_6];


end