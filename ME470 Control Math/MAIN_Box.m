% Plots Robot Arm
% Does not account for camera's ability to scan at an angle
% Current target is side center of the box

%% INITAL JOINT CONFIG
% (changing this will change the pose the IK solves for)

q_init = [0;
          0;
          0;
          -pi/2;
          0;
          0];

%% DH PARAMS
% change based on workspace ratio calculations
% total reach .94 m (with a SF)
% theoretical reach 1.1m 65% 20% and 15% split with the last three
% pegboard table is included for the demo due to being a raised height, and
% object is on the table. 
b_height = 0.0127;

a = [0.074048, 0.616]; % link 1 x-offset & 2 lengths (m)
d = [0.141675 + b_height, 0.184, 0.141]; % link 1 y-offset + pegboard thickness, 3, 4 lengths (m)



%FK = CRS_FK(q, a, d);
%takes in joint angles (q) and DH Params (a, d) in order to compute FK

%% Desired scan point on box
box_size = 11*0.0254;

b_o = [0.5-0.1397;
       -0.1397;
        0.0]; 
% for some reason placing it in the positive y quadrant leads to solving
% for the camera line thru the joint

% Point on front face of box
%{
target = [b_o(1) + box_size/2;
          b_o(2);
          b_o(3) + box_size/2];
%}
%% TARGET (VERTICIES)
target = [b_o(1) + box_size/2;
          b_o(2);
          b_o(3) + box_size];

%% Camera distance
distance = 0.30;

%% Desired Z6 direction
% Camera is on the -Y side of the box.
% Therefore it looks in +Y toward the box.

z6_des = [0;
          1;
          0];

z6_des = z6_des / norm(z6_des);


%% Desired X6 and Y6 directions
up = [0;
      0;
      1];

x6_des = cross(up,z6_des);
x6_des = x6_des/norm(x6_des);

y6_des = cross(z6_des,x6_des);
y6_des = y6_des/norm(y6_des);


%% Desired rotation matrix
R06_des = [x6_des y6_des z6_des];


%% Desired Joint 6 position
% Joint 6 = Target - distance*Z6

camera_pos_des = target - distance*z6_des;


%% Desired Joint 6 transformation

T06_des = [R06_des camera_pos_des;
           0 0 0 1];

% Solve IK
q = CRS_IK(T06_des,q_init,a,d);

% Forward kinematics
FK = CRS_FK(q,a,d);

%% Actual Joint 6 position

camera_pos_actual = FK.O0_6;


%% Actual Z6 direction

z6_actual = FK.z6;
z6_actual = z6_actual/norm(z6_actual);

%% Calculate LOS endpoint
LOS_end_actual = camera_pos_actual + distance*z6_actual;


%% Errors
position_error = camera_pos_actual - camera_pos_des;
LOS_error = LOS_end_actual - target;

%% Display results
disp("Target:")
disp(target)

disp("Desired Joint 6:")
disp(camera_pos_des)

disp("Actual Joint 6:")
disp(camera_pos_actual)

disp("Desired Z6:")
disp(z6_des)

disp("Actual Z6:")
disp(z6_actual)

disp("LOS endpoint:")
disp(LOS_end_actual)

disp("Joint 6 position error:")
disp(position_error)

disp("LOS endpoint error:")
disp(LOS_error)

%% Camera Ideal Line 
T = double(FK.H0_6);
camera_pos = T(1:3,4);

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
pts = [FK.O0, FK.O0_1, FK.O0_2, FK.O0_3, FK.O0_4, FK.O0_5, FK.O0_6];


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
text(FK.P0(1)+offset,FK.P0(2)+offset,FK.P0(3)+offset,'p')

% Length for frame axis vectors
scale = .25; 

%Plotting frame 0 green
quiver3(zeros(3,1),zeros(3,1),zeros(3,1),[scale;0;0],[0;scale;0],[0;0;scale],'g')
% quiver3 draws a set of arrows in 3D space

%Plotting frame 1 blue
quiver3(FK.H0_1(1,4),FK.H0_1(2,4),FK.H0_1(3,4),scale*FK.H0_1(1,1),scale*FK.H0_1(2,1),scale*FK.H0_1(3,1),'b')
quiver3(FK.H0_1(1,4),FK.H0_1(2,4),FK.H0_1(3,4),scale*FK.H0_1(1,2),scale*FK.H0_1(2,2),scale*FK.H0_1(3,2),'b')
quiver3(FK.H0_1(1,4),FK.H0_1(2,4),FK.H0_1(3,4),scale*FK.H0_1(1,3),scale*FK.H0_1(2,3),scale*FK.H0_1(3,3),'b')

%Plotting frame 2 magenta
quiver3(FK.H0_2(1,4),FK.H0_2(2,4),FK.H0_2(3,4),scale*FK.H0_2(1,1),scale*FK.H0_2(2,1),scale*FK.H0_2(3,1),'m')
quiver3(FK.H0_2(1,4),FK.H0_2(2,4),FK.H0_2(3,4),scale*FK.H0_2(1,2),scale*FK.H0_2(2,2),scale*FK.H0_2(3,2),'m')
quiver3(FK.H0_2(1,4),FK.H0_2(2,4),FK.H0_2(3,4),scale*FK.H0_2(1,3),scale*FK.H0_2(2,3),scale*FK.H0_2(3,3),'m')

%Plotting frame 3 yellow
quiver3(FK.H0_3(1,4),FK.H0_3(2,4),FK.H0_3(3,4),scale*FK.H0_3(1,1),scale*FK.H0_3(2,1),scale*FK.H0_3(3,1),'y')
quiver3(FK.H0_3(1,4),FK.H0_3(2,4),FK.H0_3(3,4),scale*FK.H0_3(1,2),scale*FK.H0_3(2,2),scale*FK.H0_3(3,2),'y')
quiver3(FK.H0_3(1,4),FK.H0_3(2,4),FK.H0_3(3,4),scale*FK.H0_3(1,3),scale*FK.H0_3(2,3),scale*FK.H0_3(3,3),'y')

%Plotting frame 4 cyan
quiver3(FK.H0_4(1,4),FK.H0_4(2,4),FK.H0_4(3,4),scale*FK.H0_4(1,1),scale*FK.H0_4(2,1),scale*FK.H0_4(3,1),'c')
quiver3(FK.H0_4(1,4),FK.H0_4(2,4),FK.H0_4(3,4),scale*FK.H0_4(1,2),scale*FK.H0_4(2,2),scale*FK.H0_4(3,2),'c')
quiver3(FK.H0_4(1,4),FK.H0_4(2,4),FK.H0_4(3,4),scale*FK.H0_4(1,3),scale*FK.H0_4(2,3),scale*FK.H0_4(3,3),'c')

%Plotting frame 5 black
quiver3(FK.H0_5(1,4),FK.H0_5(2,4),FK.H0_5(3,4),scale*FK.H0_5(1,1),scale*FK.H0_5(2,1),scale*FK.H0_5(3,1),'k')
quiver3(FK.H0_5(1,4),FK.H0_5(2,4),FK.H0_5(3,4),scale*FK.H0_5(1,2),scale*FK.H0_5(2,2),scale*FK.H0_5(3,2),'k')
quiver3(FK.H0_5(1,4),FK.H0_5(2,4),FK.H0_5(3,4),scale*FK.H0_5(1,3),scale*FK.H0_5(2,3),scale*FK.H0_5(3,3),'k')


%% End-effector camera axis
% End-effector X axis - red
quiver3(FK.P0(1),FK.P0(2),FK.P0(3),scale*FK.x6(1),scale*FK.x6(2),scale*FK.x6(3),'r');
% End-effector Y axis - green
quiver3(FK.P0(1),FK.P0(2),FK.P0(3),scale*FK.y6(1),scale*FK.y6(2),scale*FK.y6(3),'g');
% End-effector Z axis - blue
quiver3(FK.P0(1),FK.P0(2),FK.P0(3),scale*FK.z6(1),scale*FK.z6(2),scale*FK.z6(3),'b');

%% Camera view plot
% Draw viewing plane
patch([P1(1) P2(1) P3(1) P4(1)],[P1(2) P2(2) P3(2) P4(2)],[P1(3) P2(3) P3(3) P4(3)],'g','FaceAlpha',0.3,'EdgeColor','g','LineWidth',2);

% camera optical axis
plot3([camera_pos(1) center(1)],[camera_pos(2) center(2)],[camera_pos(3) center(3)],'r--');

% center of viewing area
plot3(center(1),center(2),center(3),'go','MarkerFaceColor','r','MarkerSize',2);
%text(center(1),center(2),center(3),'  30 cm','Color','g','FontSize',12);

% Configure the axes
axis equal % Important! Scales all three axis the same so the robot isn't squished and stretched
grid on % Draw a light grid in the background of the figure axes
xlabel('X_0 (m)')
ylabel('Y_0 (m)')
zlabel('Z_0 (m)')

%% Box

V = [b_o(1), b_o(2), b_o(3);
     b_o(1)+box_size, b_o(2), b_o(3);
     b_o(1)+box_size, b_o(2)+box_size, b_o(3);
     b_o(1), b_o(2)+box_size, b_o(3);
     b_o(1), b_o(2), b_o(3)+box_size;
     b_o(1)+box_size, b_o(2), b_o(3)+box_size;
     b_o(1)+box_size, b_o(2)+box_size, b_o(3)+box_size;
     b_o(1), b_o(2)+box_size, b_o(3)+box_size;]; % box vertices
F = [1 2 3 4;
     5 6 7 8;
     1 2 6 5;
     2 3 7 6;
     3 4 8 7;
     4 1 5 8];
% Draw box
patch('Vertices',V,'Faces',F,'FaceColor',[0.7 0.7 0.7],'FaceAlpha',0.35,'EdgeColor','k','LineWidth',1.5);

