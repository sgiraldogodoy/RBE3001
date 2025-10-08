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

%% Lab 4: Jacobian position Calculation
HT = simplify(dh2fk(robot, dh)); %HT is a simplified version of the FK matrix
p = HT(1:3,4); % p is the final position taken by the last column and the x,y,z values with respect to the joints
q = [theta1, theta2, theta3, theta4]; % vector with symbolic variables
Jp = jacobian(p, q); % Jacobian differentiation of position with respect to variables
disp(simplify(Jp)); %display symbolic position Jacobian
disp(double(subs(Jp, [theta1, theta2, theta3, theta4], [0, 0, 0, 0]))); % display position Jacobian at home position
% calculate the different Ts matrix up to certain joint
T01 = dh2fk(robot,dh(1,:)); 
T02 = dh2fk(robot,dh(1:2,:));
T03 = dh2fk(robot,dh(1:3,:));
T04 = dh2fk(robot,dh(1:4,:));
w = [T01(1:3,3),T02(1:3,3),T03(1:3,3),T04(1:3,3)]; % use the z axis from the different Ts to calculate w
disp (simplify(w)); % display symbolic w
disp(double(subs(w, [theta1, theta2, theta3, theta4], [0, 0, 0, 0]))); % display w at home position
J = [Jp;
    w]; % create Jacobian combining Jp and J0(w)
disp (simplify(J)); % display symbolic Jacobian
disp(double(subs(J, [theta1, theta2, theta3, theta4], [0, 0, 0, 0]))); % display Jacobian at home position
%turn symbolic calculation into matlab function
%jacob_func = matlabFunction(J, "File", "jacob_func", "Vars", {[theta1,theta2,theta3,theta4]});
disp(jacob_func([0,0,0,0])); %use matlab function of jacobian