

% Plots

%temp joint angles
q = [0 -pi/3 0 pi/6 pi/2 -pi/4];
%temp DH params
a = [0.1, 1.0];
d = [0.05, 0.75, 0.1];



FK = CRS_FK(q, a, d);
%takes in joint angles (q) and DH Params (a, d) in order to compute FK

%% Desired scan point

box_size = 11*0.0254;       % 11 inches = 0.2794 m
b_o = [0.5, 0.50, 0.00];    % bottom-front-left corner of box

% Center of the box
target = [b_o(1) + box_size/2;
          b_o(2);
          b_o(3) + box_size/2];

%% Desired camera position

distance = 1.5;

% Choose any convenient direction from the box to the camera
view_dir = [0;
            -1;
             0];

view_dir = view_dir / norm(view_dir);

% Camera is exactly 1.5 m from target
camera_pos = target + distance * view_dir;

%% Camera pointing direction

% Camera looks from camera toward the target
z_cam = target - camera_pos;
z_cam = z_cam / norm(z_cam);

%% Camera orientation

% Choose an arbitrary "up" direction
up = [0;0;1];

x_cam = cross(up,z_cam);
x_cam = x_cam / norm(x_cam);

y_cam = cross(z_cam,x_cam);
y_cam = y_cam / norm(y_cam);

%% Desired camera pose

R_des = [x_cam y_cam z_cam];

T_des = [R_des camera_pos;
         0 0 0 1];

%% Initial joint configuration

q_init = [0;
          -pi/3;
          0;
          pi/6;
          pi/2;
          -pi/4];

%% Solve IK

q = CRS_IK(T_des,q_init,a,d);

%% Verify with FK

FK = CRS_FK(q,a,d);

disp("Desired position:")
disp(T_des(1:3,4))

disp("Actual position:")
disp(FK.P0)

disp("Position error:")
disp(FK.P0 - T_des(1:3,4))

%{
disp("Desired rotation:")
disp(R_des)

disp("Actual rotation:")
disp(FK.R0_6)
%}


%% Camera Ideal Line (150cm)

T = double(FK.H0_6);
camera_pos = T(1:3,4);

distance = 1.50;        % meters % Distance to viewing plane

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

