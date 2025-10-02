clear all;
robot = Robot();


% Move your robot to a point where Y=0, X > 150 and Z > 150
travel_time = 5;
point1 = [0, 170, 400, -90];
joint_value  = ik3001(robot,point1);

robot.interpolate_jp(joint_value, 2000);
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

% Generate a trajectory that will move your robot in a straight line from
% your current (X, Y, Z) to the point (X, -Y, Z)
point2 = [0, -170, 400, -90];

%create coefficient matrix for all task space varibles
coeff_matrix_x = [];
coeff_matrix_y = [];
coeff_matrix_z = [];
coeff_matrix_gamma = [];

q_x = [point1(1,1); 0; point2(1,1);0 ];
q_y = [point1(1,2); 0; point2(1,2);0 ];
q_z = [point1(1,3); 0; point2(1,3);0 ];
q_gamma = [point1(1,4); 0; point2(1,4);0 ];

% Calculate the coefficients for the trajectory
coeff_matrix_x = TrajGenerator.cubic_traj(q_x, 0, travel_time);
coeff_matrix_y = TrajGenerator.cubic_traj(q_y, 0, travel_time);
coeff_matrix_z = TrajGenerator.cubic_traj(q_z, 0, travel_time);
coeff_matrix_gamma = TrajGenerator.cubic_traj(q_gamma, 0, travel_time);



x_vel = [];
y_vel = [];
z_vel = [];

position = [];
graph = [];
throwError = 0;
time_log = [];
x_log = [];
y_log = [];
z_log = [];

% xyz = fk_3001(robot,position);
% x = xyz(1,4);
% y = xyz(2,4);
% z = xyz(3,4);


%% Execute the trajectory
%robot.interpolate_jp([0 ,0,-90,0],travel_time*1000)
tic;
while toc < travel_time
    threshold = 0.1;
    cur_time = toc;
    % Evaluate your trajectory, and send your robot to its next setpoint
    eval_x = TrajGenerator.eval_traj(coeff_matrix_x,toc);
    eval_y = TrajGenerator.eval_traj(coeff_matrix_y,toc);
    eval_z = TrajGenerator.eval_traj(coeff_matrix_z,toc);
    eval_gamma = TrajGenerator.eval_traj(coeff_matrix_gamma,toc);

    % Calculate the inverse kinematics for the current target position
    pos = [eval_x(:,1), eval_y(:,1), eval_z(:,1), eval_gamma(:,1)];
    jointValues = ik3001(robot, pos);
    % Pass your target x, y, z, alpha into IK to get joint values
        
    % Move your robot using your method of choice
    robot.servo_jp(jointValues);

    % Record the joint position of your robot
    position = measure_js(robot,true,false);
    position = position(1,:);

    % Record the velocity of your robot 
    velocity = measure_js(robot,false,true);
    velocity = velocity(2,:);

    % Record the determinant of the Jacobian
    j = jacob3001(robot, position); % get jacobian

    j_pos = j(1:3, :); % take the position part of the Jacobian

    j_vel = j(4:6, :); % takes the velocity part of the Jacobian

    j_det = det(j_pos * j_pos'); % computes the determinant, wich will be used to check if position is a singularity.


    xyz = fk_3001(robot,position);
    x = xyz(1,4);
    y = xyz(2,4);
    z = xyz(3,4);

    vs = dk3001(robot, position, velocity);
    x_vel = j_vel(1,:);
    y_vel = j_vel(2,:);
    z_vel = j_vel(3,:);


    time_log(end+1,:) = cur_time;
    x_log(end+1,:) = x_vel;
    y_log(end+1,:) = y_vel;
    z_log(end+1,:) = z_vel;


    graph(end+1,:) = [y, j_det];
%     graph_x (end+1,:) = [x, travel_time];
%     graph_y (end+1,:) = [y, travel_time];
%     graph_z (end+1,:) = [z, travel_time];

    % Test if your robot is too close to a singularity, and stop if it is

    if atSingularity(robot,j_det,threshold) == 1
      throwError = 1;
      %break
    end



end

figure()
plot(time_log,x_log,"r");
hold on
plot(time_log,y_log,"g");
plot(time_log,z_log,"b");
title("XYZ Positions vs Time");
xlabel("Time (s)");
ylabel("Velocity (mm/s)");
legend("X Pos", "Y Pos", "Z Pos");
hold off


figure()
plot(graph(:,1),graph(:,2));
title("Determinant vs Y Position ");
xlabel("Y Position(mm)");
ylabel("Determinant of Jacobian");
if throwError == 1
    error('singularity reached');
end




