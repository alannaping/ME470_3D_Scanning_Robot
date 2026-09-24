function p = CRS_FK(q)
% Solve the forwards kinematics problem for the CRS robot arm.
% OUTPUT:
% p: 3x1 column vector: end effector coordinates in frame 0 (all units of
% meters)
% INPUT:

% q: 3x1 column vector: joint coordinates (all units of radians)

a1 = 1;
a2 = 1; % filler vars
d1 = 1;
d4 = 1;
d6 = 1;

a = [a1 a2 0 0 0 0];
al = [-sym(pi)/2 0 -sym(pi)/2 sym(pi)/2 -sym(pi)/2 0];
d = [d1 0 0 d4 0 d6];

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

P = H0_6*[0; 0; 0; 1]; % End-effector position w.r.t world frame
% displacement in y dir (ref figure) P0 = H0_3*P3

p = double(P(1:6));

end