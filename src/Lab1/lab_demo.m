%% USE THIS FILE TO GET SIGN OFF 3

clear

robot = Robot();  % Create a robot object to use
interpolate_time = 3; % TODO: choose a reasonable time to interpolate

%% Send the robot to its 0 position
% We don't need to collect data yet, as we're just putting the robot at its
% starting point

% YOUR CODE HERE
robot.servo_jp([0,0,0,0]); % This places robot at positions 0 in a short amount of time, ignoring interpolate time
pause(0.5); % We allow half a second before running the rest of the code and moving the robot again


%% Send the robot to an arbitrary position
a = 45; % 45 degrees will be the final position of the first joint
b = -25; % -25 degrees will be the final position of the second joint
c = 45; % 45 degrees will be the final position of the third joint
d = -10; % 45 degrees will be the final position of the forth joint
pos1 = [a b c d];  % TODO: Choose a joint position
% TODO: Initialize an array full of 0s to store the positions
% See https://www.mathworks.com/help/matlab/ref/zeros.html
% We do this because allocating memory takes a lot of time, so we only want
% to do it once
posDisplay = zeros(pos1); %Initialize the array position Display to save the position data temporarily. size is same as our pos1 array

% Initialize another array for the timestamps (or use the same array as the
% positions, your call)

times = []; % Initialize an array of unspecified size to store data

% TODO: Call a function to move the robot
robot.interpolate_jp(pos1,interpolate_time*1000); % Moving the robot to intended position in the span of 5 seconds, functions asks for milisecond so we multiply by 1000

% Collect data as the robot moves
tic;  % Start timer
while toc < interpolate_time
    % Read current joint positions (not velocities though!)
    posDisplay = measure_js(robot,true, false); % extract the position of the robot without the velocity

    % Store the positions and timesetamps in an array
    times(end+1,:) = [toc, posDisplay(1,:)]; % Store in a new row the time and the positions of the robot.
    % Hint: use 'toc' to get the current elapsed time since tic
end

%% Make your figure
% To use subfigures, you'll use the subplots feature of MATLAB.
% https://www.mathworks.com/help/matlab/ref/subplot.html

% In each subplot you create, you can use 'plot' to plot one joint value vs time
% https://www.mathworks.com/help/matlab/ref/plot.html
subplot(4,1,1);
plot(times(:,1),times(:,2));
title("position vs time of joint 1")
xlabel("Time (sec)")
ylabel("Position (deg)")

subplot(4,1,2);
plot(times(:,1),times(:,3));
title("position vs time of joint 2")
xlabel("Time (sec)")
ylabel("Position (deg)")

subplot(4,1,3);
plot(times(:,1),times(:,4));
title("position vs time of joint 3")
xlabel("Time (sec)")
ylabel("Position (deg)")

subplot(4,1,4); % Plot position vs time of forth joint value with time 
plot(times(2:end,1),times(2:end,5));
title("position vs time of joint 4")
xlabel("Time (sec)")
ylabel("Position (deg)")

% Remember titles, labels, and units!

%% Calculate time step statistics
% MATLAB may have some functions for the requested statistics...
timeDiff = [];
for i = 1: length(times)-1
    timeDiff(i,:) = times(i+1)-times(i);
end

mean = mean(timeDiff);
median = median(timeDiff);
max = max(timeDiff);
min = min(timeDiff);

boxplot(timeDiff);