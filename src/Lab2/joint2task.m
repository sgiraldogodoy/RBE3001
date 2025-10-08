% Create a robot object
clear all;

robot = Robot();
interpolate_time = 3; % TODO: choose a reasonable time to interpolate
toc_offset = 0;

% Define three joint positions to form the vertices of your triangle
theta_1 = 0;
point1 = [theta_1 , 20 , -20 , 10];
point2 = [theta_1 , -30 ,30 , -30];
point3 = [theta_1 , -20 ,10 , 20];

postDisplay = zeros(point1);

triangle = [point2;point3;point1];
% Make sure theta_1 = 0 for all of these configurations!


% Move your robot to the first vertex
robot.interpolate_jp(point1,3000);
%pause(3)
j = 0;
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
% joint-space position the entire time
for i=1:3
    % See lab_demo.m from lab 1 for inspiration on how to move your robot
    % and collect data
    
    robot.interpolate_jp(triangle(i,:),interpolate_time*1000);
    tic;
    while (toc < interpolate_time)
        postDisplay = measure_js(robot, true, false);

        times(end+1,:) = [(toc + toc_offset), postDisplay(1,:)];
    end
    %tic;
    %robot.interpolate_jp(triangle(i,:),interpolate_time*1000);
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
