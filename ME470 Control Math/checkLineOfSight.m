function [clear, minDistance, blockingLink] = checkLineOfSight(FK, target, safetyDistance)
%CHECKLINEOFSIGHT Check if the robot blocks the camera's line of sight.
%
% The camera is assumed to be located at Joint 6.
% The camera looks from Joint 6 toward the target.
%
% INPUTS:
%   FK
%       Output structure from CRS_FK().
%
%   target
%       3x1 position of the point being viewed.
%
%   safetyDistance
%       Minimum allowed distance between a robot link and the
%       camera line of sight, in meters.
%
% OUTPUTS:
%   clear
%       true  = line of sight is clear
%       false = line of sight is blocked
%
%   minDistance
%       Minimum distance between the line of sight and any robot link.
%
%   blockingLink
%       Robot link closest to the line of sight.
%
%
% EXAMPLE:
%
%   FK = CRS_FK(q,a,d);
%
%   target = [0.64; 0.50; 0.14];
%
%   safetyDistance = 0.05;
%
%   [clear, minDistance, blockingLink] = ...
%       checkLineOfSight(FK,target,safetyDistance);


%% ------------------------------------------------------------
%  Get robot joint positions
%  ------------------------------------------------------------

O0 = FK.O0;
O1 = FK.O0_1;
O2 = FK.O0_2;
O3 = FK.O0_3;
O4 = FK.O0_4;
O5 = FK.O0_5;
O6 = FK.O0_6;


%% ------------------------------------------------------------
%  Camera position
%  ------------------------------------------------------------

% The camera is located at Joint 6.

cameraPosition = O6;


%% ------------------------------------------------------------
%  Create the camera line of sight
%  ------------------------------------------------------------

% Vector from camera to target

LOS = target - cameraPosition;

LOS_length = norm(LOS);

if LOS_length < 1e-10
    error('Camera and target are at the same position.');
end

% Unit vector along the line of sight

LOS_direction = LOS / LOS_length;


%% ------------------------------------------------------------
%  Robot links
%  ------------------------------------------------------------

% Each row represents one robot link:
%
% Link 1: O0 -> O1
% Link 2: O1 -> O2
% Link 3: O2 -> O3
% Link 4: O3 -> O4
% Link 5: O4 -> O5
%
% Link 6 is NOT checked because Joint 6 is the camera.

linkStart = [O0 O1 O2 O3 O4];

linkEnd = [O1 O2 O3 O4 O5];


%% ------------------------------------------------------------
%  Initialize
%  ------------------------------------------------------------

minDistance = inf;

blockingLink = 0;

clear = true;


%% ------------------------------------------------------------
%  Check each robot link
%  ------------------------------------------------------------

for i = 1:5

    P1 = linkStart(:,i);
    P2 = linkEnd(:,i);

    % Calculate minimum distance between:
    %
    % Camera -> Target
    %
    % and
    %
    % Robot link

    distance = lineSegmentDistance( ...
        cameraPosition, ...
        target, ...
        P1, ...
        P2);


    % Store smallest distance

    if distance < minDistance

        minDistance = distance;

        blockingLink = i;

    end


    % Check clearance

    if distance < safetyDistance

        clear = false;

    end

end


%% ------------------------------------------------------------
%  Print result
%  ------------------------------------------------------------

if clear

    fprintf('\n');
    fprintf('LINE OF SIGHT: CLEAR\n');
    fprintf('Minimum clearance: %.4f m\n',minDistance);

else

    fprintf('\n');
    fprintf('LINE OF SIGHT: BLOCKED\n');
    fprintf('Minimum clearance: %.4f m\n',minDistance);
    fprintf('Closest link: %d\n',blockingLink);

end

end


%% ============================================================
%  LINE SEGMENT DISTANCE
%  ============================================================

function distance = lineSegmentDistance(P1,P2,Q1,Q2)
%LINESEGMENTDISTANCE Minimum distance between two 3D line segments.
%
% Segment 1:
%       P1 -------- P2
%
% Segment 2:
%       Q1 -------- Q2
%
% Returns the minimum distance between the two segments.


%% Vectors

u = P2 - P1;
v = Q2 - Q1;
w = P1 - Q1;


%% Dot products

a = dot(u,u);
b = dot(u,v);
c = dot(v,v);
d = dot(u,w);
e = dot(v,w);


%% Check for degenerate segments

if a < 1e-12

    % First segment is essentially a point

    distance = pointToSegmentDistance(P1,Q1,Q2);

    return

end


if c < 1e-12

    % Second segment is essentially a point

    distance = pointToSegmentDistance(Q1,P1,P2);

    return

end


%% Calculate closest points

D = a*c - b*b;


if D < 1e-12

    % Segments are nearly parallel

    s = 0;

    t = e/c;

else

    s = (b*e - c*d)/D;

    t = (a*e - b*d)/D;

end


%% Clamp parameters

s = max(0,min(1,s));

t = max(0,min(1,t));


%% Closest points

closestP = P1 + s*u;

closestQ = Q1 + t*v;


%% Distance

distance = norm(closestP - closestQ);

end


%% ============================================================
%  POINT TO LINE SEGMENT DISTANCE
%  ============================================================

function distance = pointToSegmentDistance(P,A,B)
%POINTTOSEGMENTDISTANCE Distance between point P and segment A-B.


AB = B - A;

AB_squared = dot(AB,AB);


if AB_squared < 1e-12

    distance = norm(P-A);

    return

end


t = dot(P-A,AB)/AB_squared;

t = max(0,min(1,t));


closestPoint = A + t*AB;

distance = norm(P-closestPoint);

end
