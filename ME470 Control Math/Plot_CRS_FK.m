function p = Plot_CRS_FK(q)
% Solve the forwards kinematics problem for 6DOF robot arm.
% OUTPUT:
% p: 6x1 column vector: end effector coordinates in frame 0 (all units of
% meters)
% INPUT:
% q: 6x1 column vector: joint coordinates (all units of radians)

% ideal camera distance 150cm

P = [0;0;0;1]; 

%syms t1 t2 t3 t4 t5 t6
t = [q(1) q(2)-sym(pi)/2 q(3) q(4) q(5) q(6)];

syms d1 d4 d6
syms a1 a2

a1 = 0.05;
a2 = 1; % filler vars for robot arm length
d1 = 0.05;
d4 = 1;
d6 = 0.75;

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

P0 = O0_6; % End-effector position w.r.t world frame
% displacement in y dir (ref figure) P0 = H0_3*P3

% End-effectir Position & Orientation
P0 = H0_6(1:3,4);
R0_6 = H0_6(1:3,1:3);

% End-effector axes expressed in frame 0
x6 = R0_6(:,1);
y6 = R0_6(:,2);
z6 = R0_6(:,3);

%% Camera Ideal Line (150cm)

T = double(H0_6);
camera_pos = T(1:3,4);

% Distance to viewing plane
distance = 1.50;        % meters

% Camera coordinate axes
camera_x = T(1:3,1);
camera_y = T(1:3,2);
camera_z = T(1:3,3);    % Camera pointing direction

% Normalize axes
camera_x = camera_x / norm(camera_x);
camera_y = camera_y / norm(camera_y);
camera_z = camera_z / norm(camera_z);

% Helios 2+ Narrow FOV 31x24 degree
HFOV = deg2rad(31);
VFOV = deg2rad(24);

% Center of viewing plane
center = camera_pos + distance * camera_z;

% Width and height of viewing area
width  = 2 * distance * tan(HFOV/2);
height = 2 * distance * tan(VFOV/2);

half_width  = width/2;
half_height = height/2;

% Four corners of viewing area
P1 = center + half_width*camera_x + half_height*camera_y;
P2 = center - half_width*camera_x + half_height*camera_y;
P3 = center - half_width*camera_x - half_height*camera_y;
P4 = center + half_width*camera_x - half_height*camera_y;

% Points to draw (frame 1 origin, frame 2 origin, frame 3 origin, end-effector)
pts = [O0, O0_1, O0_2, O0_3,O0_4, O0_5, O0_6];


%% Plotting
figure(1) % Open figure window 1
clf % Clear figure window 1 (erase everything in it)

% Create the plot here
% plot points for the robot and the lines that connect them
%plot3(0,0,0,pts(1,:),'.-k','LineWidth',3,'MarkerSize',20)
plot3(pts(1,:),pts(2,:),pts(3,:),'.-k','LineWidth',3,'MarkerSize',20)

hold on

% labeling p as before
offset = 0.08; %displacement of text
text(P0(1)+offset,P0(2)+offset,P0(3)+offset,'p')

% Length for frame axis vectors
scale = .25; 

%Plotting frame 0 green
quiver3(zeros(3,1),zeros(3,1),zeros(3,1),[scale;0;0],[0;scale;0],[0;0;scale],'g')
% quiver3 draws a set of arrows in 3D space

%Plotting frame 1 blue
quiver3(H0_1(1,4),H0_1(2,4),H0_1(3,4),scale*H0_1(1,1),scale*H0_1(2,1),scale*H0_1(3,1),'b')
quiver3(H0_1(1,4),H0_1(2,4),H0_1(3,4),scale*H0_1(1,2),scale*H0_1(2,2),scale*H0_1(3,2),'b')
quiver3(H0_1(1,4),H0_1(2,4),H0_1(3,4),scale*H0_1(1,3),scale*H0_1(2,3),scale*H0_1(3,3),'b')

%Plotting frame 2 magenta
quiver3(H0_2(1,4),H0_2(2,4),H0_2(3,4),scale*H0_2(1,1),scale*H0_2(2,1),scale*H0_2(3,1),'m')
quiver3(H0_2(1,4),H0_2(2,4),H0_2(3,4),scale*H0_2(1,2),scale*H0_2(2,2),scale*H0_2(3,2),'m')
quiver3(H0_2(1,4),H0_2(2,4),H0_2(3,4),scale*H0_2(1,3),scale*H0_2(2,3),scale*H0_2(3,3),'m')

%Plotting frame 3 yellow
quiver3(H0_3(1,4),H0_3(2,4),H0_3(3,4),scale*H0_3(1,1),scale*H0_3(2,1),scale*H0_3(3,1),'y')
quiver3(H0_3(1,4),H0_3(2,4),H0_3(3,4),scale*H0_3(1,2),scale*H0_3(2,2),scale*H0_3(3,2),'y')
quiver3(H0_3(1,4),H0_3(2,4),H0_3(3,4),scale*H0_3(1,3),scale*H0_3(2,3),scale*H0_3(3,3),'y')

%Plotting frame 4 cyan
quiver3(H0_4(1,4),H0_4(2,4),H0_4(3,4),scale*H0_4(1,1),scale*H0_4(2,1),scale*H0_4(3,1),'c')
quiver3(H0_4(1,4),H0_4(2,4),H0_4(3,4),scale*H0_4(1,2),scale*H0_4(2,2),scale*H0_4(3,2),'c')
quiver3(H0_4(1,4),H0_4(2,4),H0_4(3,4),scale*H0_4(1,3),scale*H0_4(2,3),scale*H0_4(3,3),'c')

%Plotting frame 5 black
quiver3(H0_5(1,4),H0_5(2,4),H0_5(3,4),scale*H0_5(1,1),scale*H0_5(2,1),scale*H0_5(3,1),'k')
quiver3(H0_5(1,4),H0_5(2,4),H0_5(3,4),scale*H0_5(1,2),scale*H0_5(2,2),scale*H0_5(3,2),'k')
quiver3(H0_5(1,4),H0_5(2,4),H0_5(3,4),scale*H0_5(1,3),scale*H0_5(2,3),scale*H0_5(3,3),'k')

%Plotting frame attached to the end-effector red
%quiver3(P0(1),P0(2),P0(3),scale*H0_6(1,1),scale*H0_6(2,1),scale*H0_6(3,1),'r')
%quiver3(P0(1),P0(2),P0(3),scale*H0_6(1,2),scale*H0_6(2,2),scale*H0_6(3,2),'r')
%quiver3(P0(1),P0(2),P0(3),scale*H0_6(1,3),scale*H0_6(2,3),scale*H0_6(3,3),'r')

%% End-effector camera axis
% End-effector X axis - red
quiver3(P0(1),P0(2),P0(3),scale*x6(1),scale*x6(2),scale*x6(3),'r');
% End-effector Y axis - green
quiver3(P0(1),P0(2),P0(3),scale*y6(1),scale*y6(2),scale*y6(3),'g');
% End-effector Z axis - blue
quiver3(P0(1),P0(2),P0(3),scale*z6(1),scale*z6(2),scale*z6(3),'b');

%% Camera view plot
% Draw 150 cm viewing plane
patch([P1(1) P2(1) P3(1) P4(1)],[P1(2) P2(2) P3(2) P4(2)],[P1(3) P2(3) P3(3) P4(3)],'g','FaceAlpha',0.3,'EdgeColor','g','LineWidth',2);

% camera optical axis
plot3([camera_pos(1) center(1)],[camera_pos(2) center(2)],[camera_pos(3) center(3)],'r--');

% center of viewing area
plot3(center(1),center(2),center(3),'go','MarkerFaceColor','r','MarkerSize',2);
text(center(1),center(2),center(3),'  150 cm','Color','g','FontSize',12);


% Configure the axes
axis equal % Important! Scales all three axis the same so the robot isn't squished and stretched
grid on % Draw a light grid in the background of the figure axes
xlabel('X_0 (m)')
ylabel('Y_0 (m)')
zlabel('Z_0 (m)')

end