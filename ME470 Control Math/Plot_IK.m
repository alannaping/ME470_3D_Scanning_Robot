% Plots Robot Arm
% Does not account for camera's ability to scan at an angle
% Current target is side center of the box

clear FK IK

%% EDITABLE PARAMETERS
box_size_inch = input("Enter the largest dimension of your object (inches): ");
%target = input("Enter a target (format [x; y; z]): ");
target = [0.590302; 0; 0.549398];

distance = 0.5;         % camera working distance
obj_dist = 1;           % distance of the object center from the robot
box_size = box_size_inch*0.0254;
obj_radius = box_size;


%% FIXED PARAMETERS - D
% INITAL JOINT CONFIG
% an initial guess (changing this will change the pose the IK solves for)

q_init = [0;
          0;
          0;
          -pi/4;
          0;
          0];



% DH PARAMS
% change based on workspace ratio calculations
% total reach .94 m (with a SF)
% theoretical reach 1.1m 65% 20% and 15% split with the last three
% pegboard table is included for the demo due to being a raised height, and
% object is on the table. 
b_height = 0.0127;

a = [0.0577875, 0.616]; % link 1 x-offset & 2 lengths (m)
d = [0.141675 + b_height, 0.1814, 0.138]; % measured 2026-12-05 (m): pegboard top to J2 axis (+ pegboard), J3 to J5 axis, J5 axis to lens centre along J6 (96 + 42)

%{
a = [0.074048, 0.616]; % link 1 x-offset & 2 lengths (m)
d = [0.141675 + b_height, 0.184, 0.138]; % link 1 y-offset + pegboard thickness, 3, 4 lengths (m)
%}

%% Sphere representing object + scan radius
radius = box_size + distance; % max object size + scanning distance

[X, Y, Z] = sphere;
x_s = X*radius;
y_s = Y*radius;
z_s = Z*radius;
ox = obj_dist;
oy = 0;
oz = box_size/2;
sphere_center = [ox;
                 oy;
                 oz];

%% Box
box_size = box_size_inch*0.0254;

b_o = [obj_dist-box_size/2;
       -box_size/2;
        0.0]; 

cam_axis = [1;0;0]; % camera positioning
HFOV = deg2rad(31);
VFOV = deg2rad(24);

%% Preferred camera position, projected onto the sphere surface

p_pref = sphere_center + radius*(target - sphere_center)/norm(target - sphere_center);
camera_pos_des = target;

%% Solve IK / FK
q  = IK(p_pref, sphere_center, radius, q_init, a, d, cam_axis);
fk = FK(q, a, d, cam_axis);

camera_pos_actual = fk.cam_pos;
cam_dir = fk.cam_dir / norm(fk.cam_dir);

%% Errors
to_center = sphere_center - camera_pos_actual;
radial_error = norm(to_center) - radius;
point_error_deg = rad2deg(acos(max(-1,min(1,dot(cam_dir, to_center/norm(to_center))))));

disp("Camera position:");      disp(camera_pos_actual)
disp("Camera direction:");     disp(cam_dir)
disp("Distance from sphere surface (m):"); disp(radial_error)
disp("Pointing error (deg):"); disp(point_error_deg)

%% Camera frame 
R          = fk.R0_6;
camera_pos = fk.cam_pos;

e_z = cam_axis(:)/norm(cam_axis);         % optical axis in frame 6
e_x = circshift(e_z,1);                   % image x
e_y = cross(e_z,e_x);                     % image y

camera_z = R*e_z;
camera_x = R*e_x;
camera_y = R*e_y;

% Sanity check: the optical axis must be perpendicular to the link axis
fprintf('dot(optical axis, link z6) = %.4f  (should be 0)\n', dot(camera_z, fk.z6));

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
pts = [fk.O0, fk.O0_1, fk.O0_2, fk.O0_3, fk.O0_4, fk.O0_5, fk.O0_6];


%% Plotting
figure(1) % Open figure window 1
clf % Clear figure window 1 (erase everything in it)

% plot points for the robot and the lines that connect them
plot3(pts(1,:),pts(2,:),pts(3,:),'.-k','LineWidth',3,'MarkerSize',20)

hold on

% labeling p as before
offset = 0.08; %displacement of text
text(fk.P0(1)+offset,fk.P0(2)+offset,fk.P0(3)+offset,'p')

% Length for frame axis vectors
scale = .25;

%Plotting frame 0 green
quiver3(zeros(3,1),zeros(3,1),zeros(3,1),[scale;0;0],[0;scale;0],[0;0;scale],'g')

%Plotting frame 1 blue
quiver3(fk.H0_1(1,4),fk.H0_1(2,4),fk.H0_1(3,4),scale*fk.H0_1(1,1),scale*fk.H0_1(2,1),scale*fk.H0_1(3,1),'b')
quiver3(fk.H0_1(1,4),fk.H0_1(2,4),fk.H0_1(3,4),scale*fk.H0_1(1,2),scale*fk.H0_1(2,2),scale*fk.H0_1(3,2),'b')
quiver3(fk.H0_1(1,4),fk.H0_1(2,4),fk.H0_1(3,4),scale*fk.H0_1(1,3),scale*fk.H0_1(2,3),scale*fk.H0_1(3,3),'b')

%Plotting frame 2 magenta
quiver3(fk.H0_2(1,4),fk.H0_2(2,4),fk.H0_2(3,4),scale*fk.H0_2(1,1),scale*fk.H0_2(2,1),scale*fk.H0_2(3,1),'m')
quiver3(fk.H0_2(1,4),fk.H0_2(2,4),fk.H0_2(3,4),scale*fk.H0_2(1,2),scale*fk.H0_2(2,2),scale*fk.H0_2(3,2),'m')
quiver3(fk.H0_2(1,4),fk.H0_2(2,4),fk.H0_2(3,4),scale*fk.H0_2(1,3),scale*fk.H0_2(2,3),scale*fk.H0_2(3,3),'m')

%Plotting frame 3 yellow
quiver3(fk.H0_3(1,4),fk.H0_3(2,4),fk.H0_3(3,4),scale*fk.H0_3(1,1),scale*fk.H0_3(2,1),scale*fk.H0_3(3,1),'y')
quiver3(fk.H0_3(1,4),fk.H0_3(2,4),fk.H0_3(3,4),scale*fk.H0_3(1,2),scale*fk.H0_3(2,2),scale*fk.H0_3(3,2),'y')
quiver3(fk.H0_3(1,4),fk.H0_3(2,4),fk.H0_3(3,4),scale*fk.H0_3(1,3),scale*fk.H0_3(2,3),scale*fk.H0_3(3,3),'y')

%Plotting frame 4 cyan
quiver3(fk.H0_4(1,4),fk.H0_4(2,4),fk.H0_4(3,4),scale*fk.H0_4(1,1),scale*fk.H0_4(2,1),scale*fk.H0_4(3,1),'c')
quiver3(fk.H0_4(1,4),fk.H0_4(2,4),fk.H0_4(3,4),scale*fk.H0_4(1,2),scale*fk.H0_4(2,2),scale*fk.H0_4(3,2),'c')
quiver3(fk.H0_4(1,4),fk.H0_4(2,4),fk.H0_4(3,4),scale*fk.H0_4(1,3),scale*fk.H0_4(2,3),scale*fk.H0_4(3,3),'c')

%Plotting frame 5 black
quiver3(fk.H0_5(1,4),fk.H0_5(2,4),fk.H0_5(3,4),scale*fk.H0_5(1,1),scale*fk.H0_5(2,1),scale*fk.H0_5(3,1),'k')
quiver3(fk.H0_5(1,4),fk.H0_5(2,4),fk.H0_5(3,4),scale*fk.H0_5(1,2),scale*fk.H0_5(2,2),scale*fk.H0_5(3,2),'k')
quiver3(fk.H0_5(1,4),fk.H0_5(2,4),fk.H0_5(3,4),scale*fk.H0_5(1,3),scale*fk.H0_5(2,3),scale*fk.H0_5(3,3),'k')


%% End-effector axes (z6 is the link axis, not the viewing direction)
% End-effector X axis - red
quiver3(fk.P0(1),fk.P0(2),fk.P0(3),scale*fk.x6(1),scale*fk.x6(2),scale*fk.x6(3),'r');
% End-effector Y axis - green
quiver3(fk.P0(1),fk.P0(2),fk.P0(3),scale*fk.y6(1),scale*fk.y6(2),scale*fk.y6(3),'g');

%% Camera view plot
% Viewing plane at 'distance'
patch([P1(1) P2(1) P3(1) P4(1)], ...
      [P1(2) P2(2) P3(2) P4(2)], ...
      [P1(3) P2(3) P3(3) P4(3)], ...
      'g','FaceAlpha',0.3,'EdgeColor','g','LineWidth',2);

% Frustum edges: camera origin to each corner of the viewing plane
corners = [P1 P2 P3 P4];
for k = 1:4
    plot3([camera_pos(1) corners(1,k)], ...
          [camera_pos(2) corners(2,k)], ...
          [camera_pos(3) corners(3,k)], 'g-', 'LineWidth', 1);
end

% Optical axis, drawn all the way to the sphere center
plot3([camera_pos(1) sphere_center(1)], ...
      [camera_pos(2) sphere_center(2)], ...
      [camera_pos(3) sphere_center(3)], 'r--', 'LineWidth', 1.5);

% Actual optical axis arrow
quiver3(camera_pos(1),camera_pos(2),camera_pos(3), ...
        scale*camera_z(1),scale*camera_z(2),scale*camera_z(3), ...
        'r','LineWidth',2,'MaxHeadSize',1);

% Center of viewing plane and sphere center markers
plot3(center(1),center(2),center(3),'go','MarkerFaceColor','g','MarkerSize',5);
plot3(sphere_center(1),sphere_center(2),sphere_center(3),'k+','MarkerSize',10,'LineWidth',1.5);

% Axis labels and grid
axis equal
grid on
xlabel('X_0 (m)')
ylabel('Y_0 (m)')
zlabel('Z_0 (m)')

%% Sphere and box
surf(x_s + ox, y_s + oy, z_s + oz, FaceColor="none");
surf(X*box_size_inch*0.0254 + ox, Y*box_size_inch*0.0254 + oy, Z*box_size_inch*0.0254 + oz, FaceColor="none", EdgeColor=[0 1 0]);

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
