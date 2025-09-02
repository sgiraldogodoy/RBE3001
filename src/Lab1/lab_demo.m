%% USE THIS FILE TO GET SIGN OFF 3

robot = Robot();  % Create a robot object to use
interpolate_time = 5; % TODO: choose a reasonable time to interpolate

%% Send the robot to its 0 position
% We don't need to collect data yet, as we're just putting the robot at its
% starting point

% YOUR CODE HERE
robot.servo_jp([0,0,0,0]);
pause(0.5);


%% Send the robot to an arbitrary position
a = 45;
b = -25;
c = 45;
d = -10;
pos1 = [a b c d];  % TODO: Choose a joint position
% TODO: Initialize an array full of 0s to store the positions
% See https://www.mathworks.com/help/matlab/ref/zeros.html
% We do this because allocating memory takes a lot of time, so we only want
% to do it once
posDisplay = zeros(pos1);

% Initialize another array for the timestamps (or use the same array as the
% positions, your call)
times = []; 

data = zeros([1,5]);


% TODO: Call a function to move the robot
robot.interpolate_jp(pos1,interpolate_time*1000);

% Collect data as the robot moves
tic;  % Start timer
while toc < interpolate_time
    % Read current joint positions (not velocities though!)
    posDisplay = measure_js(robot,true, false);

    % Store the positions and timesetamps in an array
    %posDisplay(end + 1) = toc;
    times(end+1,:) = [toc, posDisplay(1,:)];
    % Hint: use 'toc' to get the current elapsed time since tic
end

%% Make your figure
% To use subfigures, you'll use the subplots feature of MATLAB.
% https://www.mathworks.com/help/matlab/ref/subplot.html

% In each subplot you create, you can use 'plot' to plot one joint value vs
% time
% https://www.mathworks.com/help/matlab/ref/plot.html
subplot(4,1,1);
plot(times(2:end,1),times(2:end,2));
title("position vs time of joint 1")
xlabel("Time (sec)")
ylabel("Position (deg)")

subplot(4,1,2);
plot(times(2:end,1),times(2:end,3));
title("position vs time of joint 2")
xlabel("Time (sec)")
ylabel("Position (deg)")

subplot(4,1,3);
plot(times(2:end,1),times(2:end,4));
title("position vs time of joint 3")
xlabel("Time (sec)")
ylabel("Position (deg)")

subplot(4,1,4);
plot(times(2:end,1),times(2:end,5));
title("position vs time of joint 4")
xlabel("Time (sec)")
ylabel("Position (deg)")

% Remember titles, labels, and units!

%% Calculate time step statistics
% MATLAB may have some functions for the requested statistics...