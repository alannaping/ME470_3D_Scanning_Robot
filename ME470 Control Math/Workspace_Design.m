%% Workspace_Design.m
% optimizes for link length ratios based on workspace radius (hemisphere)
% visualizes box and scanning cube

clear;
clc;
close all;

%% MODIFY THESE
%% Desired hemisphere workspace radius [m]
R_desired = 0.65;

% Number of random joint configurations used for each candidate
N_workspace = 3000;
% Number of different link ratios to test
N_candidates = 200;
N_target = 5000;
% Number of points used to display the final workspace
N_final = 30000;

%% Joint Limits
q_min_deg = [-180, -140, -140, -140, -180, -180];
q_max_deg = [ 180,  140,  140,  140,  180,  180];

q_min = deg2rad(q_min_deg);
q_max = deg2rad(q_max_deg);


%% LINK RATIO SEARCH

% five geometric parameters are:
% a1 : a2 : d1 : d4 : d6

% d1 represents the base height

% The optimizer will search the four arm dimensions:
% a1 : a2 : d4 : d6

% Base height [m] 
d1 = 0.05;

% Ratio ranges
a1_range = [0.5 2.0];
a2_range = [3.0 8.0];
d4_range = [2.0 6.0];
d6_range = [0.5 2.0];


%% CREATE TARGET UPPER HEMISPHERE

% Generate points uniformly throughout the volume of the
% upper hemisphere.

% The target region is:
%       x^2 + y^2 + z^2 <= R_desired^2
%       z >= 0

fprintf('\n');
fprintf('Desired hemisphere radius: %.3f m\n',R_desired);

target_points = zeros(N_target,3);

for k = 1:N_target

    % Random direction
    direction = randn(1,3);

    direction = direction / norm(direction);


    % Force direction into upper hemisphere
    if direction(3) < 0
        direction(3) = -direction(3);
    end

    % Random radius
    % r = R * rand^(1/3)
    % approximately uniform volume density.

    r = R_desired * rand^(1/3);
    target_points(k,:) = r * direction;

end


%% GENERATE JOINT CONFIGURATIONS
% use same joint config

Q = zeros(N_workspace,6);

for k = 1:N_workspace

    Q(k,:) = q_min + ...
        rand(1,6).*(q_max-q_min);

end


%% GENERATE LINK RATIO CANDIDATES

ratios = zeros(N_candidates,4);
for k = 1:N_candidates
    ratios(k,1) = a1_range(1) + rand*(a1_range(2)-a1_range(1));
    ratios(k,2) = a2_range(1) + rand*(a2_range(2)-a2_range(1));
    ratios(k,3) = d4_range(1) + rand*(d4_range(2)-d4_range(1));
    ratios(k,4) = d6_range(1) + rand*(d6_range(2)-d6_range(1));
end


%% SEARCH

best_score = inf;
best_ratio = [];
best_lengths = [];
best_workspace = [];
best_coverage = 0;

for candidate = 1:N_candidates

    % Normalize current ratio
 
    ratio = ratios(candidate,:);
    ratio = ratio / max(ratio);

    % Temporary link lengths

    a1 = ratio(1);
    a2 = ratio(2);
    d4 = ratio(3);
    d6 = ratio(4);

    a_test = [a1 a2];
    d_test = [d1 d4 d6];

    % Calculate workspace

    workspace = zeros(N_workspace,3);

    for k = 1:N_workspace
        q = Q(k,:);
        FK = CRS_FK(q,a_test,d_test);
        workspace(k,:) = FK.P0';
    end

    % Find current maximum radius

    radius = sqrt(workspace(:,1).^2 + workspace(:,2).^2 + workspace(:,3).^2);
    max_radius = max(radius);

    if max_radius < 1e-8
        continue;
    end

    % Scale so the maximum sampled reach equals the desired hemisphere radius

    scale = R_desired / max_radius;
    workspace_scaled = workspace * scale;

    upper = workspace_scaled(:,3) >= 0;
    workspace_upper = workspace_scaled(upper,:);

    if isempty(workspace_upper)

        continue;

    end

    % A target point is considered reachable if a sampled
    % workspace point is sufficiently close to it.

    % The tolerance is based on the desired sphere radius.

    tolerance = 0.05 * R_desired;
    reachable_count = 0;

    % Process target points in batches

    batch_size = 250;

    for start_index = 1:batch_size:N_target

        end_index = min(start_index + batch_size - 1,N_target);
        targets_batch = target_points(start_index:end_index,:);

        for j = 1:size(targets_batch,1)
            target = targets_batch(j,:);
            distance_squared = (workspace_upper(:,1)-target(1)).^2 + (workspace_upper(:,2)-target(2)).^2 + (workspace_upper(:,3)-target(3)).^2;

            if min(distance_squared) <= tolerance^2
                reachable_count = reachable_count + 1;
            end
        end
    end

    coverage = reachable_count / N_target;

    % Calculate physical link lengths
 
    a1_scaled = a1 * scale;
    a2_scaled = a2 * scale;
    d4_scaled = d4 * scale;
    d6_scaled = d6 * scale;

    % Penalize excessive link length

    total_length = a1_scaled + a2_scaled + d4_scaled + d6_scaled;
    length_penalty = 0.02 * total_length / R_desired;

    % Score
    % Higher coverage is better
    % We convert it to an error so that LOWER score is better

    score = (1 - coverage) + length_penalty;

    % Save best candidate

    if score < best_score
        best_score = score;
        best_ratio = ratio;
        best_lengths = [a1_scaled,a2_scaled,d4_scaled,d6_scaled];
        best_workspace = workspace_scaled;
        best_coverage = coverage;
    end
end

% DISPLAY BEST DESIGN

fprintf('\n');
fprintf(' BEST\n');

fprintf('Upper hemisphere radius: %.4f m\n', ...
    R_desired);

fprintf('\n');
fprintf('Link ratio:\n');
fprintf('a1 : a2 : d4 : d6\n');
fprintf('%.3f : %.3f : %.3f : %.3f\n',best_ratio(1),best_ratio(2),best_ratio(3),best_ratio(4));
fprintf('\n');

fprintf('Physical dimensions:\n');
fprintf('a1 = %.4f m\n',best_lengths(1));
fprintf('a2 = %.4f m\n',best_lengths(2));
fprintf('d1 = %.4f m\n',d1);
fprintf('d4 = %.4f m\n',best_lengths(3));
fprintf('d6 = %.4f m\n',best_lengths(4));
fprintf('\n');

fprintf('Total arm dimensions:\n');

fprintf('a1 + a2 + d4 + d6 = %.4f m\n', ...
    sum(best_lengths));


fprintf('\n');

fprintf('Upper hemisphere coverage: %.2f %%\n', ...
    best_coverage*100);


fprintf('\n');

fprintf('Optimization score: %.6f\n', ...
    best_score);

% FINAL WORKSPACE

Q_final = zeros(N_final,6);

for k = 1:N_final
    Q_final(k,:) = q_min + rand(1,6).*(q_max-q_min);
end

workspace_final = zeros(N_final,3);

a_best = [best_lengths(1),best_lengths(2)];
d_best = [d1,best_lengths(3),best_lengths(4)];

for k = 1:N_final
    FK = CRS_FK(Q_final(k,:),a_best,d_best);
    workspace_final(k,:) = FK.P0';
end


%% PLOT

upper_final = workspace_final(:,3) >= 0;
workspace_final_upper = workspace_final(upper_final,:);


%% DESIRED UPPER HEMISPHERE

[Xs,Ys,Zs] = sphere(50);

% Remove bottom half
Zs(Zs < 0) = NaN;

Xs = R_desired * Xs;
Ys = R_desired * Ys;
Zs = R_desired * Zs;

% PLOT

figure(2);
clf;
hold on;

% Desired hemisphere
surf(Xs,Ys,Zs,'FaceColor',[0.2 0.6 1.0],'FaceAlpha',0.15,'EdgeColor','none');

% Workspace
scatter3(workspace_final_upper(:,1),workspace_final_upper(:,2),workspace_final_upper(:,3),4,workspace_final_upper(:,3),'filled');

% Robot base
plot3(0,0,0,'ko','MarkerSize',10,'MarkerFaceColor','k');

% 11-inch box and 0.3 m workspace boundary

% 11 inch box
box_size = 11 * 0.0254;     % 0.2794 m

% Extra workspace around the box
workspace_extra = 0.30;     % 0.30 m on each side

% inside 11inch
box_center = [0.5, 0.0, 0.1397]; % z axis to center the box

box_min = box_center - box_size/2;
box_max = box_center + box_size/2;

V_box = [
    box_min(1) box_min(2) box_min(3);
    box_max(1) box_min(2) box_min(3);
    box_max(1) box_max(2) box_min(3);
    box_min(1) box_max(2) box_min(3);
    box_min(1) box_min(2) box_max(3);
    box_max(1) box_min(2) box_max(3);
    box_max(1) box_max(2) box_max(3);
    box_min(1) box_max(2) box_max(3)
];

F_box = [
    1 2 3 4;
    5 6 7 8;
    1 2 6 5;
    2 3 7 6;
    3 4 8 7;
    4 1 5 8
];

patch('Vertices',V_box,'Faces',F_box,'FaceColor',[0.7 0.7 0.7],'FaceAlpha',0.30,'EdgeColor','k','LineWidth',2);

% Outer box
outer_size = box_size + 2*workspace_extra;

outer_min = box_center - outer_size/2;
outer_max = box_center + outer_size/2;

V_outer = [
    outer_min(1) outer_min(2) outer_min(3);
    outer_max(1) outer_min(2) outer_min(3);
    outer_max(1) outer_max(2) outer_min(3);
    outer_min(1) outer_max(2) outer_min(3);
    outer_min(1) outer_min(2) outer_max(3);
    outer_max(1) outer_min(2) outer_max(3);
    outer_max(1) outer_max(2) outer_max(3);
    outer_min(1) outer_max(2) outer_max(3)
];

F_outer = [
    1 2 3 4;
    5 6 7 8;
    1 2 6 5;
    2 3 7 6;
    3 4 8 7;
    4 1 5 8
];


patch('Vertices',V_outer,'Faces',F_outer,'FaceColor','none','FaceAlpha',0,'EdgeColor','r','LineWidth',2.5,'LineStyle','--');


%% Circle of desired hemisphere
theta_circle = linspace(0,2*pi,200);
plot3(R_desired*cos(theta_circle),R_desired*sin(theta_circle),zeros(size(theta_circle)),'b--','LineWidth',1.5);


%% Formatting
axis equal;
grid on;
box on;

xlabel('X_0 (m)');
ylabel('Y_0 (m)');
zlabel('Z_0 (m)');


title(sprintf('Upper Hemisphere Workspace - %.2f m Radius',R_desired));

colorbar;
colormap turbo;

legend('Desired upper hemisphere','Reachable workspace','Robot base','Hemisphere boundary','Location','best');

view(45,30);

% WORKSPACE LIMITS


fprintf('\n');
fprintf(' FINAL WORKSPACE LIMITS\n');

fprintf('X range:\n');
fprintf('  %.4f to %.4f m\n', min(workspace_final_upper(:,1)), max(workspace_final_upper(:,1)));
fprintf('\n');

fprintf('Y range:\n');
fprintf('  %.4f to %.4f m\n', min(workspace_final_upper(:,2)), max(workspace_final_upper(:,2)));
fprintf('\n');

fprintf('Z range:\n');
fprintf('  %.4f to %.4f m\n',min(workspace_final_upper(:,3)),max(workspace_final_upper(:,3)));

% MAXIMUM RADIUS

r_final = sqrt(workspace_final_upper(:,1).^2 + workspace_final_upper(:,2).^2 + workspace_final_upper(:,3).^2);
fprintf('\n');

fprintf('Maximum sampled upper-hemisphere radius:\n');
fprintf('  %.4f m\n',max(r_final));