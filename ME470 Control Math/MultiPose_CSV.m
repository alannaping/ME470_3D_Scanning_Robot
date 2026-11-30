% CSV Multipose Write

% there are 8 poses for each size

filename = 'Poses.csv';

for size = 1:0.5:11

    poses = Sphere_MultiPose(size);
    writematrix(poses, 'Poses.csv', 'WriteMode', 'append');

end