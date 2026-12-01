% CSV Multipose Write

% there are 8 poses for each size

filename = 'Poses.csv';

max = 11;
min = 1;
step = 0.5;

for size = min:step:max

    poses = Sphere_MultiPose(size);
    writematrix(poses, 'Poses.csv', 'WriteMode', 'append');
    fprintf('%f inch poses complete \n', size);

end

fprintf('Pose calculations complete ( min: %f in max: %f in step: %f in), view Poses.csv \n', min, max, step);