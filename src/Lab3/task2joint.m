% Create a robot object
clear all;

robot = Robot();
travel_time = 5;  % CHOOSE SOMETHING REASONABLE
toc_offset = 0;

% Define three [x, y, z, alpha] positions for your end effector that all
% lie upon the x-z plane of your robot
theta_1 = 0;
point1 = [theta_1 , 20 , -20 , 10];
point2 = [theta_1 , -30 ,30 , -30];
point3 = [theta_1 , -20 ,10 , 20];

triangle = [point1;point2;point3];
%create coefficient matrix for all task space varibles
coeff_matrix_x = [];
coeff_matrix_y = [];
coeff_matrix_z = [];
coeff_matrix_gamma = [];


x_val = [];
y_val = [];
z_val = [];
gamma = [];

%loops thorugh all points and find the task space for each one
for i = 1:3
    triangle(i,:);
    fk_1 = fk_3001(robot, triangle(i,:));
    x_val(end + 1,:) = fk_1(1,4);
    y_val(end + 1,:) = fk_1(2,4);
    z_val(end + 1,:) = fk_1(3,4);
    gamma(end + 1,:) = triangle(i,4);
end

store = [];

%loops thorugh and finds the coeffmatrix 
for i = 1:3
    %gets the next vertex in the triangle, loops if the end vertiex
    j = i+1;
    if j == 4
        j = 1;
    end

    for k = 1:4
        %creates the boundary conditions
        q_x = [x_val(i,:); 0; x_val(j,:);0 ];
        q_y = [y_val(i,:); 0; y_val(j,:);0 ];
        q_z = [z_val(i,:); 0; z_val(j,:);0 ];
        store(:, end+1) = q_z;
        q_gamma = [gamma(i,:); 0; gamma(j,:);0 ];

        % Calculate the coefficients for the trajectory
        coeff_matrix_x(i,:) = TrajGenerator.cubic_traj(q_x, 0, travel_time);
        coeff_matrix_y(i,:) = TrajGenerator.cubic_traj(q_y, 0, travel_time);
        coeff_matrix_z(i,:) = TrajGenerator.cubic_traj(q_z, 0, travel_time);
        coeff_matrix_gamma(i,:) = TrajGenerator.cubic_traj(q_gamma, 0, travel_time);
    
    end
end
% For each leg of your triangle, calculate the TASK SPACE trajectory
% between each vetex. Remember, to calculate a task space trajectory 
% you will need to create individual trajectories for x, y, z, and alpha.

% Move your robot to the first vertex

robot.interpolate_jp(point1,travel_time * 1000);
j = 0;
%makes sure we are not recording
while j ~= 1
    vel = measure_js(robot,false,true);
    if ~all(vel(2,:) == 0)
        j = 2;
    elseif all(vel(2,:) == 0) && j == 2
        j = 1;
    end
end

times = [];


% Create a for loop that sends your robot to each vertex, recording the
% JOINT-SPACE position the entire time
for i=1:3
    tic;
    while toc < travel_time
        % Evaluate your trajectory using eval_traj
        postDisplay = measure_js(robot, true, false);
        times(end+1,:) = [(toc + toc_offset), postDisplay(1,:)];


        eval_x = TrajGenerator.eval_traj(coeff_matrix_x(i,:),toc)
        eval_y = TrajGenerator.eval_traj(coeff_matrix_y(i,:),toc)
        eval_z = TrajGenerator.eval_traj(coeff_matrix_z(i,:),toc)
        eval_gamma = TrajGenerator.eval_traj(coeff_matrix_gamma(i,:),toc)

        % Calculate the inverse kinematics for the current target position
        pos = [eval_x(:,1), eval_y(:,1), eval_z(:,1), eval_gamma(:,1)];
        jointValues = ik3001(robot, pos);
        % Pass your target x, y, z, alpha into IK to get joint values
        
        % Move your robot using your method of choice
        robot.servo_jp(jointValues);
    end
    toc_offset = toc_offset + toc
end

% Loop through all collected data and convert it from joint-space to task
% space using your fk3001 function

taskVal = [];
for i= 1:(length(times))
    taskVal(:,:,end+1) = fk_3001(robot,times(i,2:end));
end

% Plot the trajectory of your robot in x-y-z space using scatter3
% https://www.mathworks.com/help/matlab/ref/scatter3.html
x = taskVal(1,4,2:end);
y = taskVal(2,4,2:end);
z = taskVal(3,4,2:end);
size = size(x,3);
x = reshape(x, [], 1);
y = reshape(y , [], 1);
z = reshape(z, [], 1);
figure()
scatter3(x,y,z)
axis equal
xlabel("X (in mm)")
ylabel("Y (in mm)")
zlabel("Z (in mm)")
title("EE Position in Task space")
hold off


% Plot the trajectory of your robot in theta2-theta3-theta-4 space using
% scatter3
figure()
scatter3(times(:,3),times(:,4),times(:,5))
axis equal
xlabel("Joint 2 (in deg)")
ylabel("Joint 3 (in deg)")
zlabel("Joint 4 (in deg)")
title("EE Position in Joint Space")
