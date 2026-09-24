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

%{

function [q, fval, exitflag] = CRS_IK(T_des, q_init, a, d)
% CRS_IK
% 6DOF inverse kinematics using position and orientation.
%
% INPUT:
%   T_des  - desired 4x4 end-effector transformation matrix
%   q_init - initial guess for joint angles
%   a      - DH parameters
%   d      - DH parameters
%
% OUTPUT:
%   q        - joint angles
%   fval     - final IK error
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

    % Forward kinematics
    FK = CRS_FK(q,a,d);

    % Current pose
    p_current = FK.P0;
    R_current = FK.R0_6;

    % Desired pose
    p_des = T_des(1:3,4);
    R_des = T_des(1:3,1:3);

    %% Position error

    e_position = p_current - p_des;

    %% Orientation error

    R_error = R_des * R_current';

    % Convert rotation matrix error to rotation vector

    trace_value = (trace(R_error)-1)/2;

    % Prevent numerical problems with acos
    trace_value = max(-1,min(1,trace_value));

    theta = acos(trace_value);

    if abs(theta) < 1e-8

        e_orientation = [0;0;0];

    else

        e_orientation = ...
            theta/(2*sin(theta)) * ...
            [R_error(3,2) - R_error(2,3);
             R_error(1,3) - R_error(3,1);
             R_error(2,1) - R_error(1,2)];

    end

    %% Weighting

    position_weight = 1;
    orientation_weight = 0.2;

    %% Combined error

    error = [position_weight * e_position;
             orientation_weight * e_orientation];

end

%} 
