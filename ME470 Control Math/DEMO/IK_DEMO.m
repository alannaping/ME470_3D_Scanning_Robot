function [q, fval, exitflag] = IK_DEMO(p_pref, c, R, q_init, a, d, cam_axis, verbose)
if nargin < 8, verbose = true; end     % default: print the report
% Camera must (1) lie on sphere of radius R about c, (2) look at c.
% p_pref is a soft preference for position on the sphere (resolves redundancy).
% q5 = q6 = 0 are frozen.

options = optimoptions('lsqnonlin','Display','off', ...
    'FunctionTolerance',1e-12,'StepTolerance',1e-12, ...
    'OptimalityTolerance',1e-12,'MaxIterations',2000, ...
    'MaxFunctionEvaluations',20000);

q_min = [-pi; -85*pi/180; -5*pi/180; -95*pi/180];
q_max = [ pi;  85*pi/180;  185*pi/180;  95*pi/180];


q_init = q_init(:);
q1234  = max(q_min, min(q_max, q_init(1:4)));

% Seed q1 from the preferred position's azimuth so we start near the right side
q1_seed = atan2(p_pref(2), p_pref(1));

initial_guesses = [
    q1234';
    q1_seed, q1234(2), q1234(3), q1234(4);
    q1_seed, -pi/3, -pi/2,  pi/2;
    q1_seed, -pi/3,  pi/2, -pi/2;
    q1_seed,  pi/3, -pi/2,  pi/2;
    q1_seed,  pi/3,  pi/2, -pi/2;
    q1_seed,  0,     0,     0;
    q1_seed, -pi/4,  pi/4, -pi/2;
    q1_seed,  pi/4, -pi/4,  pi/2;
    q1_seed,  pi/4, -pi/4, -pi/2;
    q1_seed, -pi/4,  pi/4,  pi/2;
];

best_resnorm = Inf; best_q = []; 
solutions = []; errors = []; elbow_heights = [];

for k = 1:size(initial_guesses,1)
    q_guess = max(q_min, min(q_max, initial_guesses(k,:)'));

    [q_test,resnorm,~,flag] = lsqnonlin( ...
        @(q) IK_error(q,p_pref,c,R,a,d,cam_axis), ...
        q_guess, q_min, q_max, options);

    FK = FK_DEMO([q_test;0;0],a,d,cam_axis);

    v = c - FK.P0;
    sphere_err = abs(norm(v) - R);
    ang_err = acos(max(-1,min(1,dot(FK.cam_dir, v/norm(v)))));

    if resnorm < best_resnorm
        best_resnorm = resnorm; best_q = q_test;
    end

    valid = flag > 0 && sphere_err < 1e-3 && ang_err < deg2rad(1);
    if valid
        solutions = [solutions; q_test'];
        errors = [errors; resnorm];
        elbow_heights = [elbow_heights; FK.O0_2(3) - FK.O0_1(3)];
    end
end

if ~isempty(solutions)
    up = find(elbow_heights >= 0);
    if ~isempty(up)
        [~,i] = min(errors(up)); idx = up(i);
    else
        [~,idx] = min(errors);
        warning('IK:NoUpperArm','No upper-arm solution found.');
    end
    q = [solutions(idx,:)'; 0; 0];
    exitflag = 1;
else
    if isempty(best_q), q = [q_init(1:4);0;0];
    else,               q = [best_q;0;0]; end
    exitflag = -1;
    warning('IK:ApproximateSolution','No solution passed validation. Returning best approximation.');
end

% Diagnostics
% Diagnostics
FKf = FK_DEMO(q,a,d,cam_axis);
v = c - FKf.P0;
fval = IK_error(q,p_pref,c,R,a,d,cam_axis);

if verbose
    fprintf('\n========== IK RESULTS ==========\n');
    fprintf('Joint angles (deg): '); disp(rad2deg(q'));
    fprintf('Distance-to-sphere error: %.4f mm\n', (norm(v)-R)*1000);
    fprintf('Pointing error: %.4f deg\n', rad2deg(acos(max(-1,min(1,dot(FKf.cam_dir,v/norm(v)))))));
    fprintf('Exit flag: %d\n================================\n\n', exitflag);
end
end


function r = IK_error(q,p_pref,c,R,a,d,cam_axis)
FK = FK_DEMO([q(1:4);0;0],a,d,cam_axis);

p = FK.P0;
v = c - p;
dist = norm(v);
u = v/dist;                       % direction from camera to sphere center

e_sphere = dist - R;              % camera on sphere surface
e_dir    = FK.cam_dir - u;        % camera axis points at center
e_pref   = p - p_pref;            % weak pull toward preferred spot

r = [1.0  * e_sphere;
     1.0  * e_dir;
     0.05 * e_pref];
end