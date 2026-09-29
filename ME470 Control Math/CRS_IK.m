function [q, fval, exitflag] = CRS_IK(T_des, q_init, a, d)
% CRS_IK
%
% Inverse kinematics for the CRS robot.
%
% The IK solves for:
%   1. End-effector position
%   2. End-effector +Z direction
%
% Multiple initial guesses are attempted so that the solver can find
% different IK branches.
%
% The solution is then checked for the desired upper-arm configuration.
%
% INPUT:
%   T_des  - desired 4x4 transformation matrix
%   q_init - initial joint configuration (6x1)
%   a      - DH link parameters
%   d      - DH link parameters
%
% OUTPUT:
%   q        - solved joint angles
%   fval     - final IK error
%   exitflag - fsolve exit flag


%% ================================================================
% Solver options
% ================================================================

options = optimoptions('fsolve', ...
    'Algorithm','levenberg-marquardt', ...
    'Display','off', ...
    'FunctionTolerance',1e-10, ...
    'StepTolerance',1e-10, ...
    'MaxIterations',2000, ...
    'MaxFunctionEvaluations',10000);


%% ================================================================
% Initial guesses
% ================================================================

% Make sure q_init is a column vector
q_init = q_init(:);


% Try several different configurations.
%
% The important changes are primarily to joints 2 and 3, since these
% generally determine the shoulder/elbow configuration.

initial_guesses = [

    % Original configuration
    q_init';

    % Opposite joint 3
    q_init(1), q_init(2), -q_init(3), q_init(4), q_init(5), q_init(6);

    % Opposite joint 2
    q_init(1), -q_init(2), q_init(3), q_init(4), q_init(5), q_init(6);

    % Opposite joints 2 and 3
    q_init(1), -q_init(2), -q_init(3), q_init(4), q_init(5), q_init(6);

    % More strongly elbow-up
    q_init(1), -pi/3, -pi/2, q_init(4), q_init(5), q_init(6);

    % Another elbow configuration
    q_init(1), -pi/3, pi/2, q_init(4), q_init(5), q_init(6);

    % Opposite shoulder configuration
    q_init(1), pi/3, -pi/2, q_init(4), q_init(5), q_init(6);

    % Opposite shoulder/elbow configuration
    q_init(1), pi/3, pi/2, q_init(4), q_init(5), q_init(6)
];


%% ================================================================
% Storage for valid solutions
% ================================================================

solutions = [];
errors = [];
exitflags = [];
elbow_heights = [];


%% ================================================================
% Try each initial guess
% ================================================================

for k = 1:size(initial_guesses,1)

    q_guess = initial_guesses(k,:)';


    % Run IK
    [q_test,fval_test,exitflag_test] = fsolve( ...
        @(q) IK_error(q,T_des,a,d), ...
        q_guess, ...
        options);


    %% Check solution

    FK_test = CRS_FK(q_test,a,d);


    % Position error
    position_error = norm( ...
        FK_test.P0 - T_des(1:3,4));


    % Direction error
    z_current = FK_test.R0_6(:,3);
    z_current = z_current / norm(z_current);

    z_des = T_des(1:3,3);
    z_des = z_des / norm(z_des);

    direction_error = norm( ...
        cross(z_current,z_des));


    %% Total error

    total_error = position_error + direction_error;


    %% Elbow position

    shoulder_z = FK_test.O0_1(3);
    elbow_z = FK_test.O0_2(3);

    elbow_height = elbow_z - shoulder_z;


    %% Check whether solution is valid

    valid_solution = ...
        exitflag_test > 0 && ...
        position_error < 1e-6 && ...
        direction_error < 1e-6;


    %% Store valid solution

    if valid_solution

        solutions = [solutions; q_test'];

        errors = [errors; total_error];

        exitflags = [exitflags; exitflag_test];

        elbow_heights = [elbow_heights; elbow_height];

    end

end


%% ================================================================
% Check whether any solutions were found
% ================================================================

if isempty(solutions)

    warning('CRS_IK:NoSolution', ...
        'No valid IK solution was found.');

    % Return the original initial guess
    q = q_init;

    fval = ones(6,1) * Inf;

    exitflag = -1;

    return

end


%% ================================================================
% Find upper-arm solutions
% ================================================================

% Upper-arm condition:
%
%       elbow Z > shoulder Z
%
% This means the elbow is physically above the shoulder in the
% world/frame-0 Z direction.

upper_arm_indices = elbow_heights >= 0;


%% ================================================================
% Select solution
% ================================================================

if any(upper_arm_indices)

    % Only consider upper-arm solutions
    upper_indices = find(upper_arm_indices);

    % Find the upper-arm solution with the smallest error
    [~,best_local_index] = min(errors(upper_indices));

    best_index = upper_indices(best_local_index);

else

    % No upper-arm solution was found.
    %
    % Fall back to the solution with the smallest IK error.

    warning('CRS_IK:NoUpperArmSolution', ...
        'No upper-arm solution was found. Using lowest-error solution.');

    [~,best_index] = min(errors);

end


%% ================================================================
% Return selected solution
% ================================================================

q = solutions(best_index,:)';

fval = IK_error(q,T_des,a,d);

exitflag = exitflags(best_index);


%% ================================================================
% Display configuration information
% ================================================================

FK_final = CRS_FK(q,a,d);

shoulder_z = FK_final.O0_1(3);
elbow_z = FK_final.O0_2(3);

fprintf('\n');
fprintf('CRS IK solution:\n');
fprintf('  Shoulder Z = %.6f m\n',shoulder_z);
fprintf('  Elbow Z    = %.6f m\n',elbow_z);

if elbow_z >= shoulder_z
    fprintf('  Configuration: UPPER ARM\n');
else
    fprintf('  Configuration: LOWER ARM\n');
end

fprintf('  Position error  = %.3e m\n', ...
    norm(FK_final.P0 - T_des(1:3,4)));

fprintf('  Direction error = %.3e\n', ...
    norm(cross(FK_final.R0_6(:,3),T_des(1:3,3))));

fprintf('\n');


end



%% ================================================================
% IK ERROR FUNCTION
% ================================================================

function error = IK_error(q,T_des,a,d)
% Calculates the IK error.
%
% The error consists of:
%
%   1. End-effector position error
%   2. End-effector +Z direction error
%
% Camera roll around the +Z axis is not constrained.


%% Forward kinematics

FK = CRS_FK(q,a,d);


%% Current position

p_current = FK.P0;


%% Desired position

p_des = T_des(1:3,4);


%% Position error

e_position = p_current - p_des;


%% Current camera direction

z_current = FK.R0_6(:,3);

z_current = z_current / norm(z_current);


%% Desired camera direction

z_des = T_des(1:3,3);

z_des = z_des / norm(z_des);


%% Direction error

e_direction = cross(z_current,z_des);


%% Weighting

position_weight = 1.0;

direction_weight = 1.0;


%% Combined error

error = [
    position_weight * e_position;
    direction_weight * e_direction
];

end


%{
function [q, fval, exitflag] = CRS_IK(T_des, q_init, a, d)
% CRS_IK
% Inverse kinematics for the CRS robot.
%
% This IK solves for:
%   1. End-effector position
%   2. End-effector +Z axis direction
%
% It does NOT constrain camera roll about the +Z axis.
%
% INPUT:
%   T_des  - desired 4x4 camera pose
%   q_init - initial joint configuration (6x1)
%   a      - DH link parameters
%   d      - DH link parameters
%
% OUTPUT:
%   q        - solved joint angles
%   fval     - final error vector
%   exitflag - fsolve exit flag

    options = optimoptions('fsolve', ...
        'Algorithm','levenberg-marquardt', ...
        'Display','iter', ...
        'FunctionTolerance',1e-10, ...
        'StepTolerance',1e-10, ...
        'MaxIterations',2000, ...
        'MaxFunctionEvaluations',10000);

    [q,fval,exitflag] = fsolve( ...
        @(q) IK_error(q,T_des,a,d), ...
        q_init, ...
        options);

end


function error = IK_error(q,T_des,a,d)

    %% Forward kinematics

    FK = CRS_FK(q,a,d);

    %% Current position

    p_current = FK.P0;

    %% Desired position

    p_des = T_des(1:3,4);

    %% Position error

    e_position = p_current - p_des;


    %% Current camera direction

    % The camera optical axis is the +Z axis of frame 6
    z_current = FK.R0_6(:,3);

    % Make sure it is normalized
    z_current = z_current / norm(z_current);


    %% Desired camera direction

    z_des = T_des(1:3,3);

    % Make sure it is normalized
    z_des = z_des / norm(z_des);


    %% Camera direction error

    % Cross product gives an error vector perpendicular
    % to both the current and desired directions.
    %
    % If the two directions are aligned:
    %
    %       cross(z_current,z_des) = [0;0;0]
    %
    e_direction = cross(z_current,z_des);


    %% Weighting

    position_weight = 1.0;

    direction_weight = 1.0;


    %% Combined IK error

    error = [position_weight * e_position;
             direction_weight * e_direction];

end
%}