% Move your robot to a point where Y=0, X > 150 and Z > 150

% Generate a trajectory that will move your robot in a straight line from
% your current (X, Y, Z) to the point (X, -Y, Z)

%% Execute the trajectory
travelTime = 100000000;
tic;
while toc < travelTime
    % Evaluate your trajectory, and send your robot to its next setpoint

    % Record the joint position of your robot

    % Record the determinant of the Jacobian

    % Test if your robot is too close to a singularity, and stop if it is
end