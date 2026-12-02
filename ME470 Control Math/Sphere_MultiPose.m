
function poses = Sphere_MultiPose(box_size_in)
% Plots Robot Arm - 6 DOF, multiple scan poses
% Each pose: camera on the sphere surface, looking at the sphere center
% Requires: CRS_IK.m (8-input version), CRS_FK.m (with cam_axis), DH_HTM.m

%% INITAL JOINT CONFIG
% (also the starting guess for the first pose; later poses start from the
%  previous solution so neighbouring poses stay close in joint space)

box_size_inch = box_size_in;

q_init = [0;
          0;
          0;
          -pi/4;
          0;
          0];

%% DH PARAMS
b_height = 0.0127; % 0.0127;

a = [0.074048, 0.616]; % link 1 x-offset & 2 lengths (m)
d = [0.141675 + b_height, 0.184, 0.138]; % link 1 y-offset + pegboard thickness, 3, 4 lengths (m)

distance = 0.50;             % viewing plane distance for the plot (m)
camera_offset = 0.04025; % camera is forward set, will account for this in viewing distance
scan_offset = distance - camera_offset;

obj_dist = 0.7;

%% Sphere representing object + scan radius
radius = box_size_inch*0.0254 + scan_offset; % max object size + scanning distance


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
box_size = box_size_inch*0.0254;

b_o = [obj_dist-(box_size/2);
       -(box_size/2);
        0.0];

%% Camera
cam_axis = [1;0;0];          % camera viewing axis in frame 6
HFOV = deg2rad(31);          % Helios 2+ narrow FOV 31x24 degree
VFOV = deg2rad(24);

%% Multi-point settings
N_points = 8;                          % max number of poses to keep
az_list  = deg2rad(-60:20:60);         % azimuth sweep (0 = facing the robot)
el_list  = deg2rad([0 20 40 60]);      % elevation sweep
min_sep  = 0.10;                       % min spacing between kept camera positions (m)
z_min    = 0.05;                       % reject cameras below this height (m)

%% Search candidate points on the sphere
warning('off','CRS_IK:ApproximateSolution');
warning('off','CRS_IK:NoUpperArm');

sols = struct('q',{},'pos',{},'p_pref',{});
kept_pos = zeros(3,0);
q_prev = q_init;
dir_flip = 1;

for el = el_list

    % serpentine sweep in azimuth keeps consecutive poses close together
    az_order = az_list;
    if dir_flip < 0, az_order = fliplr(az_list); end
    dir_flip = -dir_flip;

    for az = az_order

        % direction from sphere center toward the robot side
        u = [-cos(el)*cos(az);
              cos(el)*sin(az);
              sin(el)];
        p_pref = sphere_center + radius*u;

        [q_k,~,flag] = CRS_IK(p_pref,sphere_center,radius,q_prev,a,d,cam_axis,false);
        if flag ~= 1, continue; end            % not reachable

        FKk = CRS_FK(q_k,a,d,cam_axis);
        pos = FKk.P0;

        if pos(3) < z_min, continue; end       % too low (table collision)
        if ~isempty(kept_pos) && any(vecnorm(kept_pos - pos) < min_sep)
            continue;                          % duplicate of a kept pose
        end

        kept_pos(:,end+1) = pos;               %#ok<SAGROW>
        sols(end+1) = struct('q',q_k,'pos',pos,'p_pref',p_pref); %#ok<SAGROW>
        q_prev = q_k;                          % warm start for the next point
    end
end

warning('on','CRS_IK:ApproximateSolution');
warning('on','CRS_IK:NoUpperArm');

%{
fprintf('%d reachable poses found.\n', numel(sols));
if isempty(sols)
    error('No reachable points. Widen az_list/el_list or check cam_axis and joint limits.');
end
%}

% Thin down to N_points, evenly spread through the list
if numel(sols) > N_points
    sols = sols(round(linspace(1,numel(sols),N_points)));
end

%% Report
%{
fprintf('\nPose |  q1      q2      q3      q4      q5      q6   (deg) | radial err (mm) | point err (deg)\n');
for k = 1:numel(sols)
    FKk = CRS_FK(sols(k).q,a,d,cam_axis);
    v = sphere_center - FKk.P0;
    fprintf('%4d | %s | %10.3f | %10.3f\n', k, ...
        sprintf('%7.2f ',rad2deg(sols(k).q)), ...
        (norm(v)-radius)*1000, ...
        rad2deg(acos(max(-1,min(1,dot(FKk.cam_dir/norm(FKk.cam_dir),v/norm(v)))))));
end
%}

% poses are in degrees 
poses = [rad2deg(sols(1).q), rad2deg(sols(2).q), rad2deg(sols(3).q), rad2deg(sols(4).q), rad2deg(sols(5).q), rad2deg(sols(6).q), rad2deg(sols(7).q), rad2deg(sols(8).q)];
% display(poses);

%% Plot

%{

figure(1); clf; hold on
colors = lines(numel(sols));
scale = 0.25;

% Static scene: scan sphere, object sphere, box
surf(x_s+ox, y_s+oy, z_s+oz, 'FaceColor','none','EdgeColor',[0.8 0.8 0.8]);
surf(X*box_size_inch*0.0254 + ox, Y*box_size_inch*0.0254 + oy, Z*box_size_inch*0.0254 + oz, ...
     'FaceColor','none','EdgeColor',[0 1 0]);

V = [b_o(1), b_o(2), b_o(3);
     b_o(1)+box_size, b_o(2), b_o(3);
     b_o(1)+box_size, b_o(2)+box_size, b_o(3);
     b_o(1), b_o(2)+box_size, b_o(3);
     b_o(1), b_o(2), b_o(3)+box_size;
     b_o(1)+box_size, b_o(2), b_o(3)+box_size;
     b_o(1)+box_size, b_o(2)+box_size, b_o(3)+box_size;
     b_o(1), b_o(2)+box_size, b_o(3)+box_size];
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch('Vertices',V,'Faces',F,'FaceColor',[0.7 0.7 0.7],'FaceAlpha',0.35, ...
      'EdgeColor','k','LineWidth',1.5);
plot3(sphere_center(1),sphere_center(2),sphere_center(3),'k+','MarkerSize',10,'LineWidth',1.5);

% World frame
quiver3(zeros(3,1),zeros(3,1),zeros(3,1),[scale;0;0],[0;scale;0],[0;0;scale],'g');

% One arm pose + view cone per solution
for k = 1:numel(sols)
    FKk = CRS_FK(sols(k).q,a,d,cam_axis);
    pts = FKk.pts;
    col = colors(k,:);

    % arm
    plot3(pts(1,:),pts(2,:),pts(3,:),'.-','Color',col,'LineWidth',2.5,'MarkerSize',16);
    text(pts(1,end),pts(2,end),pts(3,end)+0.04,sprintf('%d',k), ...
         'Color',col,'FontWeight','bold');

    % view plane + cone
    [P, cam_pos] = camera_corners(FKk,cam_axis,distance,HFOV,VFOV);
    patch(P(1,:),P(2,:),P(3,:),col,'FaceAlpha',0.25,'EdgeColor',col,'LineWidth',1.5);
    for i = 1:4
        plot3([cam_pos(1) P(1,i)],[cam_pos(2) P(2,i)],[cam_pos(3) P(3,i)],'-','Color',col);
    end

    % optical axis through to the sphere center
    plot3([cam_pos(1) sphere_center(1)],[cam_pos(2) sphere_center(2)], ...
          [cam_pos(3) sphere_center(3)],'--','Color',col);
end

xlabel('X_0 (m)'); ylabel('Y_0 (m)'); zlabel('Z_0 (m)');
grid on

% Final axis settings
axis equal
xlim(xlim); ylim(ylim); zlim(zlim);   % freeze limits so rotating doesn't rescale
daspect([1 1 1]);
view(3)
rotate3d on

%}

%% ---------- local function (must stay at the very end of the file) ----------
    function [P, cam_pos] = camera_corners(FK,cam_axis,distance,HFOV,VFOV)
    R = FK.R0_6;
    e_z = cam_axis(:)/norm(cam_axis);
    e_x = circshift(e_z,1);
    e_y = cross(e_z,e_x);
    cx = R*e_x;  cy = R*e_y;  cz = R*e_z;
    cam_pos = FK.P0;

    ctr = cam_pos + distance*cz;
    hw = distance*tan(HFOV/2);
    hh = distance*tan(VFOV/2);
    P = [ctr + hw*cx + hh*cy, ...
         ctr - hw*cx + hh*cy, ...
         ctr - hw*cx - hh*cy, ...
         ctr + hw*cx - hh*cy];       % 3x4, one corner per column
end

end