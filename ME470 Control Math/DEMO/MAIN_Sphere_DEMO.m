% Plots Robot Arm
% Does not account for camera's ability to scan at an angle
% Current target is side center of the box

%% INITAL JOINT CONFIG
% (changing this will change the pose the IK solves for)

q_init = [0;
          0;
          0;
          -pi/4;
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

%% Sphere representing object + scan radius
radius = 11*0.0254 + 0.3; % max object size + scanning distance
obj_dist = -1;

[X, Y, Z] = sphere;
x_s = X*radius;
y_s = Y*radius;
z_s = Z*radius;
ox = obj_dist;
oy = 0;
oz = 0.1397;
sphere_center = [ox;
                 oy;
                 oz];

%% Box
box_size = 11*0.0254;

b_o = [obj_dist-0.1397;
       -0.1397;
        0.0]; 

%% Camera mounting: viewing axis in frame 6 (perpendicular to link axis)
cam_axis = [1;0;0];     % try [0;1;0] if your camera is mounted on y6

%% Preferred camera position, projected onto the sphere surface
target = [0.590302; 0; 0.549398];
p_pref = sphere_center + radius*(target - sphere_center)/norm(target - sphere_center);

%% Multi-point settings
N_points = 6;                          % how many poses to keep
az_list  = deg2rad(-60:15:60);         % azimuth sweep (0 = facing the robot)
el_list  = deg2rad([-10 10 30 50]);    % elevation sweep
min_sep  = 0.10;                       % min spacing between kept camera positions (m)
z_min    = 0.05;                       % reject cameras below this height (m)

HFOV = deg2rad(31);  VFOV = deg2rad(24);   % Helios 2+ narrow FOV

%% Search candidate points on the sphere
warning('off','IK:ApproximateSolution');
warning('off','IK:NoUpperArm');

sols = struct('q',{},'pos',{},'p_pref',{});
kept_pos = zeros(3,0);

for el = el_list
    for az = az_list
        % direction from sphere center toward the robot side
        u = [-cos(el)*cos(az);
              cos(el)*sin(az);
              sin(el)];
        p_pref = sphere_center + radius*u;

        [q_k,~,flag] = IK_DEMO(p_pref,sphere_center,radius,q_init,a,d,cam_axis,false);
        if flag ~= 1, continue; end            % not reachable

        FKk = FK_DEMO(q_k,a,d,cam_axis);
        pos = FKk.P0;

        if pos(3) < z_min, continue; end       % too low (table collision)
        if ~isempty(kept_pos) && any(vecnorm(kept_pos - pos) < min_sep)
            continue;                          % duplicate of a kept pose
        end

        kept_pos(:,end+1) = pos;
        sols(end+1) = struct('q',q_k,'pos',pos,'p_pref',p_pref);
    end
end
warning('on','IK:ApproximateSolution');
warning('on','IK:NoUpperArm');

fprintf('%d reachable poses found.\n', numel(sols));
if isempty(sols), error('No reachable points. Widen az_list/el_list or check cam_axis.'); end

% Thin down to N_points, evenly spread through the list
if numel(sols) > N_points
    sols = sols(round(linspace(1,numel(sols),N_points)));
end

%% Report
for k = 1:numel(sols)
    FKk = FK_DEMO(sols(k).q,a,d,cam_axis);
    v = sphere_center - FKk.P0;
    fprintf('Pose %d: q(deg) = [%s]  radial err = %.3f mm  point err = %.3f deg\n', k, ...
        num2str(rad2deg(sols(k).q(1:3))',' %7.2f'), ...
        (norm(v)-radius)*1000, ...
        rad2deg(acos(max(-1,min(1,dot(FKk.cam_dir,v/norm(v)))))));
end

%% Plot
figure(1); clf; hold on
colors = lines(numel(sols));

% Static scene: sphere and box
surf(x_s+ox, y_s+oy, z_s+oz, 'FaceColor','none','EdgeColor',[0.8 0.8 0.8]);
V = [b_o(1), b_o(2), b_o(3);
     b_o(1)+box_size, b_o(2), b_o(3);
     b_o(1)+box_size, b_o(2)+box_size, b_o(3);
     b_o(1), b_o(2)+box_size, b_o(3);
     b_o(1), b_o(2), b_o(3)+box_size;
     b_o(1)+box_size, b_o(2), b_o(3)+box_size;
     b_o(1)+box_size, b_o(2)+box_size, b_o(3)+box_size;
     b_o(1), b_o(2)+box_size, b_o(3)+box_size];
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch('Vertices',V,'Faces',F,'FaceColor',[0.7 0.7 0.7],'FaceAlpha',0.35,'EdgeColor','k','LineWidth',1.5);
plot3(sphere_center(1),sphere_center(2),sphere_center(3),'k+','MarkerSize',10,'LineWidth',1.5);

% One arm pose + view cone per solution
for k = 1:numel(sols)
    FKk = FK_DEMO(sols(k).q,a,d,cam_axis);
    pts = FKk.pts;
    col = colors(k,:);

    % arm
    plot3(pts(1,:),pts(2,:),pts(3,:),'.-','Color',col,'LineWidth',2.5,'MarkerSize',16);
    text(pts(1,end),pts(2,end),pts(3,end)+0.04,sprintf('%d',k),'Color',col,'FontWeight','bold');

    % view plane + cone
    [P, ~, cam_pos] = camera_corners(FKk,cam_axis,distance,HFOV,VFOV);
    patch(P(1,:),P(2,:),P(3,:),col,'FaceAlpha',0.25,'EdgeColor',col,'LineWidth',1.5);
    for i = 1:4
        plot3([cam_pos(1) P(1,i)],[cam_pos(2) P(2,i)],[cam_pos(3) P(3,i)],'-','Color',col);
    end

    % optical axis through to the sphere center
    plot3([cam_pos(1) sphere_center(1)],[cam_pos(2) sphere_center(2)],[cam_pos(3) sphere_center(3)],'--','Color',col);
end

xlabel('X_0 (m)'); ylabel('Y_0 (m)'); zlabel('Z_0 (m)');
grid on
axis equal

%% ---------- local function (must be at the very end of the file) ----------
function [P, camera_axes, cam_pos] = camera_corners(FK,cam_axis,distance,HFOV,VFOV)
    R = FK.R0_6;
    e_z = cam_axis(:)/norm(cam_axis);
    e_x = circshift(e_z,1);
    e_y = cross(e_z,e_x);
    cx = R*e_x;  cy = R*e_y;  cz = R*e_z;
    camera_axes = [cx cy cz];
    cam_pos = FK.P0;

    ctr = cam_pos + distance*cz;
    hw = distance*tan(HFOV/2);
    hh = distance*tan(VFOV/2);
    P = [ctr + hw*cx + hh*cy, ...
         ctr - hw*cx + hh*cy, ...
         ctr - hw*cx - hh*cy, ...
         ctr + hw*cx - hh*cy];       % 3x4, one corner per column
end