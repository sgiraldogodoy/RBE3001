% Move your robot to a point where Y=0, X > 150 and Z > 150

% Generate a trajectory that will move your robot in a straight line from
% your current (X, Y, Z) to the point (X, -Y, Z)

%% Execute the trajectory
travelTime = 100000000;
interal = 0.01;
tic;
while toc < travelTime
    threshold = 1;
    travelTime = 100000000;
    interal = 0.01;
    % Evaluate your trajectory, and send your robot to its next setpoint

    % Record the joint position of your robot
    y_val = [];

    % Record the determinant of the Jacobian
    j_det = [];

    % Test if your robot is too close to a singularity, and stop if it is
     for y = 0:interal:travelTime
        y_val(end+1) = y;
        j_det(end+1) = det_val;

    end

end