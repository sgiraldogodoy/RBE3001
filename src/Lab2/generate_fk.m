%% Step 1: Define your symbolic DH table
% See sym_example.m for guidance on how to define symbolic variables
% Remember: you CAN freely mix symbolic variables and plain-ol numbers.
robot = Robot();

syms theta1 theta2 theta3 theta4; % Joint variables in degrees
d0 = 36.076; % mm
d1 = 96.326 - d0; % mm
opp = 128; % opp in right triangle
adj = 24; % adjacent in right triangle
l2 = sqrt((opp^2)+(adj^2)); % mm 
l3 = 124; % mm 
l4 = 133.4; % mm
phi = atand(opp/adj); % degrees
alpha = -90; % degrees

dh = [
    0,d0,0,0;
    theta1,d1,0,alpha;
    theta2-phi,0,l2,0;
    theta3+phi,0,l3,0;
    theta4,0,l4,0
    ];



%% Step 2: Pass your symbolic DH table into dh2fk to get your symbolic 
% FK matrix
% It's really that simple. MATLAB will leave everything unsolved
% Show this to an SA for SIGN-OFF #4
disp(simplify(dh2fk(robot, dh)));
disp(double(dh2fk(robot, subs(dh, [theta1, theta2, theta3, theta4], [0, 0, 0, 0]))));

%% Step 3: Feed your symbolic FK matrix into 'matlabFunction' to turn it
% into a floating point precision function that runs fast.

%fk_func = matlabFunction(dh2fk(robot,dh), "File", "fk_function", "Vars", {[theta1,theta2,theta3,theta4]});

% Write the fk_3001 function in Robot.m to complete sign-off #5

% Curiosity bonus (0 points): replicate the timeit experiment I did in
% sym_example.m to compare the matlabFunction FK function to just using
% subs to substitute the variables.

disp(double(fk_3001(robot,[0,0,0,0])));




