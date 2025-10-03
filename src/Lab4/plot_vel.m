% Create a robot object
clear all;

robot = Robot();
travel_time = 3;  % CHOOSE SOMETHING REASONABLE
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

x_vel = [];
y_vel = [];
z_vel = [];
x = [];
y = [];
z = [];

position = [];
graph = [];
throwError = 0;
time_log = [];
x_log = [];
y_log = [];
z_log = [];
x_log_esp = [];
y_log_esp = [];
z_log_esp = [];

vel = [];
pos_time = [];
vel_time = []; 



% Create a for loop that sends your robot to each vertex, recording the
% JOINT-SPACE position the entire time
for i=1:3
    tic;
    while toc < travel_time
        % Evaluate your trajectory using eval_traj
        eval_x = TrajGenerator.eval_traj(coeff_matrix_x(i,:),toc);
        eval_y = TrajGenerator.eval_traj(coeff_matrix_y(i,:),toc);
        eval_z = TrajGenerator.eval_traj(coeff_matrix_z(i,:),toc);
        eval_gamma = TrajGenerator.eval_traj(coeff_matrix_gamma(i,:),toc);

        % Calculate the inverse kinematics for the current target position
        pos = [eval_x(:,1), eval_y(:,1), eval_z(:,1), eval_gamma(:,1)];
        vel = [eval_x(:,2), eval_y(:,2), eval_z(:,2), eval_gamma(:,2)];
        pos_time(end +1,:) = pos;
        vel_time(end+1,:) = vel;
        
        jointValues = ik3001(robot, pos);
        % Pass your target x, y, z, alpha into IK to get joint values
        
        % Move your robot using your method of choice
        robot.servo_jp(jointValues);
        
        position = measure_js(robot,true,false);
        position = position(1,:);
    
        % Record the velocity of your robot 
        velocity = measure_js(robot,false,true);
        velocity = velocity(2,:);
    
        % Record the determinant of the Jacobian
        j = jacob3001(robot, position); % get jacobian
        j_eval = jacob3001(robot, pos);
        vs_eval = j_eval * vel';
    
        j_pos = j(1:3, :); % take the position part of the Jacobian
    
        j_vel = j(4:6, :); % takes the velocity part of the Jacobian
    
        j_det = det(j_pos * j_pos'); % computes the determinant, wich will be used to check if position is a singularity.
    
        %calcuate the postion of the EE
        xyz = fk_3001(robot,position);
        x(end+1,:) = xyz(1,4);
        y(end+1,:) = xyz(2,4);
        z(end+1,:) = xyz(3,4);
    
        %calulate the linear and angulaur velocity compared to base
        vs = dk3001(robot, position, velocity);
        x_vel = vs(1,:);
        y_vel = vs(2,:);
        z_vel = vs(3,:);

        x_esp_vel = eval_x(:,2);
        y_esp_vel = eval_y(:,2);
        z_esp_vel = eval_z(:,2);

        %log all the value to graph 
        time_log(end+1,:) = (toc + toc_offset);
        x_log(end+1,:) = x_vel;
        y_log(end+1,:) = y_vel;
        z_log(end+1,:) = z_vel;
        x_log_esp(end+1,:) = x_esp_vel;
        y_log_esp(end+1,:) = y_esp_vel;
        z_log_esp(end+1,:) = z_esp_vel;

    end
    toc_offset = toc_offset + toc
end
%graph
figure()
plot(time_log,x_log,"r");
hold on
plot(time_log,y_log,"g");
plot(time_log,z_log,"b");
plot(time_log,x_log_esp, "r",LineStyle="--");
plot(time_log,y_log_esp, "g",LineStyle="--");
plot(time_log,z_log_esp, "b",LineStyle="--");
title("XYZ Measured and Caluclated Velocity vs Time");
xlabel("Time (s)");
ylabel("Velocity (mm/s)");
legend("measured X vel", "measured Y vel", "measured Z vel", ...
        "espected X vel", "espected Y vel", "espected Z vel");

hold off
