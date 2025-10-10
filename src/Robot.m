% (c) 2023 Robotics Engineering Department, WPI
% Skeleton Robot class for OpenManipulator-X Robot for RBE 3001

classdef Robot < OM_X_arm
    % Many properties are abstracted into OM_X_arm and DX_XM430_W350. classes
    % Hopefully, you should only need what's in this class to accomplish everything.
    % But feel free to poke around!
    properties
        mDim; % Stores the robot link dimentions (mm)
        mOtherDim; % Stores extraneous second link dimensions (mm)
    end

    methods
        % Creates constants and connects via serial
        % Super class constructor called implicitly
        % Add startup functionality here
        function self = Robot()
            % Change robot to position mode with torque enabled by default
            % Feel free to change this as desired
            self.writeMode('p');
            self.writeMotorState(true);

            % Set the robot to move between positions with a 5 second profile
            % change here or call writeTime in scripts to change
            self.writeTime(2);
        end

        % Sends the joints to the desired angles
        % goals [1x4 double] - angles (degrees) for each of the joints to go to
        function writeJoints(self, goals)
            if checkSafe(goals)
                goals = mod(round(goals .* DX_XM430_W350.TICKS_PER_DEG + DX_XM430_W350.TICK_POS_OFFSET), DX_XM430_W350.TICKS_PER_ROT);
                self.bulkReadWrite(DX_XM430_W350.POS_LEN, DX_XM430_W350.GOAL_POSITION, goals);
            end
        end

        % Creates a time based profile (trapezoidal) based on the desired times
        % This will cause writePosition to take the desired number of
        % seconds to reach the setpoint. Set time to 0 to disable this profile (be careful).
        % time [double] - total profile time in s. If 0, the profile will be disabled (be extra careful).
        % acc_time [double] - the total acceleration time (for ramp up and ramp down individually, not combined)
        % acc_time is an optional parameter. It defaults to time/3.
      
        function writeTime(self, time, acc_time)
            if (~exist("acc_time", "var"))
                acc_time = time / 3;
            end

            time_ms = time * DX_XM430_W350.MS_PER_S;
            acc_time_ms = acc_time * DX_XM430_W350.MS_PER_S;

            disp("time")
            disp(time_ms)
            disp("acc time")
            disp(acc_time_ms)

            self.bulkReadWrite(DX_XM430_W350.PROF_ACC_LEN, DX_XM430_W350.PROF_ACC, acc_time_ms);
            self.bulkReadWrite(DX_XM430_W350.PROF_VEL_LEN, DX_XM430_W350.PROF_VEL, time_ms);
        end
        
        % Sets the gripper to be open or closed
        % Feel free to change values for open and closed positions as desired (they are in degrees)
        % open [boolean] - true to set the gripper to open, false to close
        function writeGripper(self, open)
            if open
                self.gripper.writePosition(-10);
            else
                self.gripper.writePosition(55);
            end
        end

        % Sets position holding for the joints on or off
        % enable [boolean] - true to enable torque to hold last set position for all joints, false to disable
        function writeMotorState(self, enable)
            self.bulkReadWrite(DX_XM430_W350.TORQUE_ENABLE_LEN, DX_XM430_W350.TORQUE_ENABLE, enable);
        end

        % Supplies the joints with the desired currents
        % currents [1x4 double] - currents (mA) for each of the joints to be supplied
        function writeCurrents(self, currents)
            currentInTicks = round(currents .* DX_XM430_W350.TICKS_PER_mA);
            self.bulkReadWrite(DX_XM430_W350.CURR_LEN, DX_XM430_W350.GOAL_CURRENT, currentInTicks);
        end

        % Change the operating mode for all joints:
        % https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/#operating-mode11
        % mode [string] - new operating mode for all joints
        % "current": Current Control Mode (writeCurrent)
        % "velocity": Velocity Control Mode (writeVelocity)
        % "position": Position Control Mode (writePosition)
        % Other provided but not relevant/useful modes:
        % "ext position": Extended Position Control Mode
        % "curr position": Current-based Position Control Mode
        % "pwm voltage": PWM Control Mode
        function writeMode(self, mode)
            switch mode
                case {'current', 'c'} 
                    writeMode = DX_XM430_W350.CURR_CNTR_MD;
                case {'velocity', 'v'}
                    writeMode = DX_XM430_W350.VEL_CNTR_MD;
                case {'position', 'p'}
                    writeMode = DX_XM430_W350.POS_CNTR_MD;
                case {'ext position', 'ep'} % Not useful normally
                    writeMode = DX_XM430_W350.EXT_POS_CNTR_MD;
                case {'curr position', 'cp'} % Not useful normally
                    writeMode = DX_XM430_W350.CURR_POS_CNTR_MD;
                case {'pwm voltage', 'pwm'} % Not useful normally
                    writeMode = DX_XM430_W350.PWM_CNTR_MD;
                otherwise
                    error("setOperatingMode input cannot be '%s'. See implementation in DX_XM430_W350. class.", mode)
            end

            lastVelTimes = self.bulkReadWrite(DX_XM430_W350.PROF_VEL_LEN, DX_XM430_W350.PROF_VEL);
            lastAccTimes = self.bulkReadWrite(DX_XM430_W350.PROF_ACC_LEN, DX_XM430_W350.PROF_ACC);

            self.writeMotorState(false);
            self.bulkReadWrite(DX_XM430_W350.OPR_MODE_LEN, DX_XM430_W350.OPR_MODE, writeMode);
            self.writeTime(lastVelTimes(1) / 1000, lastAccTimes(1) / 1000);
            self.writeMotorState(true);
        end

        % Gets the current joint positions, velocities, and currents
        % readings [3x4 double] - The joints' positions, velocities,
        % and efforts (deg, deg/s, mA)
        function readings = getJointsReadings(self)
            readings = zeros(3,4);
            
            readings(1, :) = (self.bulkReadWrite(DX_XM430_W350.POS_LEN, DX_XM430_W350.CURR_POSITION) - DX_XM430_W350.TICK_POS_OFFSET) ./ DX_XM430_W350.TICKS_PER_DEG;
            readings(2, :) = self.bulkReadWrite(DX_XM430_W350.VEL_LEN, DX_XM430_W350.CURR_VELOCITY) ./ DX_XM430_W350.TICKS_PER_ANGVEL;
            readings(3, :) = self.bulkReadWrite(DX_XM430_W350.CURR_LEN, DX_XM430_W350.CURR_CURRENT) ./ DX_XM430_W350.TICKS_PER_mA;
        end

        % Sends the joints at the desired velocites
        % vels [1x4 double] - angular velocites (deg/s) for each of the joints to go at
        function writeVelocities(self, vels)
            vels = round(vels .* DX_XM430_W350.TICKS_PER_ANGVEL);
            self.bulkReadWrite(DX_XM430_W350.VEL_LEN, DX_XM430_W350.GOAL_VELOCITY, vels);
        end
    
        %% LAB 1-----------------------------------------------------------
        % ALL code for lab 1 goes in this section ONLY

        function servo_jp(self, q)
        %SERVO_JP Send robot to a joint configuration
        % Inputs:
        %    q: a [1x4] vector containing the target joint positions
            
            % YOUR CODE HERE
            % Hint: look at lab1_base.m to see how to move your robot
            % Hint 2: don't set the travel time to 0, as that causes 
            %         ~unintended behaviors~; do something small like
            %         0.001
            self.interpolate_jp(q,300);

        end
        
        function interpolate_jp(self, q, time)
        %INTERPOLATE_JP Send robot to a joint configuration over a period of time
        % Inputs:
        %    q: a [1x4] vector containing the target joint positions
        %    t: a scalar that tells how long to take to travel to the new position
        %       in milliseconds

            % YOUR CODE HERE
            self.writeTime(time/1000);
            self.writeJoints(q);

        end

        function q_curr = measure_js(robot, GETPOS, GETVEL)
        %MEASURED_JS Get the current position and velocity of the robot
        % Inputs:
        %    GETPOS: a boolean indicating whether or not to retrieve joint
        %            positions
        %    GETVEL: a boolean indicating whether or not to retrieve joint
        %            velocities
        % Outputs:
        %    q_curr: a [2x4] matrix whose top row contains joint positions (0s if
        %            GETPOS is false), and whose bottom row contains joint 
        %            velocities
        
            % This line gets the current positions of the joints
            % (robot.bulkReadWrite(DX_XM430_W350.POS_LEN, DX_XM430_W350.CURR_POSITION) - DX_XM430_W350.TICK_POS_OFFSET) ./ DX_XM430_W350.TICKS_PER_DEG;
            
            % This line gets the current joint velocities
            % (robot.bulkReadWrite(DX_XM430_W350.VEL_LEN, DX_XM430_W350.CURR_VELOCITY) ./ DX_XM430_W350.TICKS_PER_ANGVEL);
            
            % YOUR CODE HERE
            % Hint: Only collect the data you need; serial read operations
            %       are expensive!
            pos = [0,0,0,0];
            vel = [0,0,0,0];
            if GETPOS
                pos = (robot.bulkReadWrite(DX_XM430_W350.POS_LEN, DX_XM430_W350.CURR_POSITION) - DX_XM430_W350.TICK_POS_OFFSET) ./ DX_XM430_W350.TICKS_PER_DEG;
            end
            if GETVEL
                vel = (robot.bulkReadWrite(DX_XM430_W350.VEL_LEN, DX_XM430_W350.CURR_VELOCITY) ./ DX_XM430_W350.TICKS_PER_ANGVEL);
            end

            q_curr = [pos; 
                      vel];

        
        end
        %% END LAB 1 CODE -------------------------------------------------
        %% BEGIN LAB 2 CODE -----------------------------------------------
        function ht = dh2mat(self, dh_row)
        %DH2MAT Gives the transformation matrix for a given row of a DH table
        % Inputs:
        %    dh_row: a [1x4] vector containing representing a single row of a DH
        %            table
        % Outputs: 
        %    ht: a [4x4] matrix representing the transformation defined by the DH
        %        row

            % YOUR CODE HERE
            % Hint: Use the degree version of trig functions
            theta = dh_row(1,1);
            d = dh_row(1,2);
            l = dh_row(1,3);
            alpha = dh_row(1,4);
            ht = [cosd(theta), -sind(theta)*cosd(alpha), sind(theta)*sind(alpha), l*cosd(theta);
                 sind(theta), cosd(theta)*cosd(alpha), -cosd(theta)*sind(alpha), l*sind(theta);
                 0, sind(alpha), cosd(alpha), d;
                 0, 0, 0, 1];
        end

        function ht = dh2fk(self, dh_tab)
        %DH2MAT_R Calculates FK from a DH table
        % Inputs:
        %    dh_tab: a [nx4] matrix representing a DH table
        % Outputs: 
        %    ht: a [4x4] matrix representing the transformation defined by the DH
        %        table

            % YOUR CODE HERE
            % Hint: Recall from lecture that the full FK of a manipulator can
            % be obtained by post multiplying all the HT matrices from each row
            % of the DH table
    
            % Hint 2: You just wrote a function to calculate the HT matrix
            % corresponding to one row of the DH table
            n = size(dh_tab,1);
            ht = eye(4); %ht is a 4x4 identity matrix... eye creates an identity matrix
            for i = 1:n
                ht = ht * self.dh2mat(dh_tab(i,:)); % ht multiplies by the identity matrix
            end
        end

        % YOUR CODE HERE
        % Write a function fk3001 that takes in an array of four joint
        % values and uses your matlabFunction'd FK to generate the FK of
        % your robot

        % Hint: All non-static methods (which this is) should take "self" as
        % their first argument
        function fk = fk_3001(self, joint_values)
            %fk_3001 calculates the FK for the robot arm used in rbe3001
            %from given joint values
            %Inputs:
            %   joint_values: a [1X4] matrix representing the joint values
            %   of the robot. 
            %Outputs:
            %   fk: a [4X4] matrix representing the transformation for
            %   Forward Kinematics of the rbe 3001 robot. 

            fk = fk_function(joint_values);
            
        end

      

        %% END LAB 2 CODE
        %% BEGIN LAB 3 CODE
        function qs = ik3001(self, pos)
            %IK3001_R Calculates IK for the OMX arm
            % Inputs:
            %    pos: a [nx4] matrix [x, y, z, alpha] representing a target pose in
            %    task space
            % Outputs: 
            %    qs: a [1x4] matrix representing the joint values needed to reach the
            %    target position
            
            x = pos(1);
            y = pos(2);
            z = pos(3);
            alpha = pos(4);
            

            % YOUR CODE HERE
            % Hint: MATLAB debugger is your very best friend in the
            % entire world right now

            % TODO: Before running calculations, make sure
            %   1. The length of the x, y, z vector is less than the
            %      length of the extended robot arm
            %   2. The z-value is not negative
            % Feel free to add any other invalid input conditions,
            % but these are the bare minimum

            d0 = 36.076; % mmjoint_value
            d1 = 96.326 - d0; % mm
            opp = 128; % opp in right triangle
            adj = 24; % adjacent in right triangle
            l2 = sqrt((opp^2)+(adj^2)); % mm
            l3 = 124; % mm
            lee = 133.4; % mm
            phi = atan2d(opp,adj); % degrees

            theta0 = atan2d(y,x); % degrees
            xc = x - lee*cosd(alpha)*cosd(theta0);
            yc = y - lee*cosd(alpha)*sind(theta0);
            zc = z + lee*sind(alpha);
            a = sqrt((xc^2)+(yc^2));
            b = zc - (d0 + d1);
            h = sqrt((a^2)+(b^2));
            omega = atan2d(a,b);
            zeta = acosd(LawOfCosine(l2,h,l3));
            gamma = omega - zeta;
            theta1 = gamma - 90 + phi;
            beta = acosd(-LawOfCosine(l2,l3,h));
            theta2 = beta - phi;
            theta3 = alpha - gamma - beta + 90;

            if z<0
                error('z value is negative');
                
            end
            if sqrt((xc^2)+(yc^2)+((zc-d0-d1)^2)) > (opp+l3)
                error('out of bounds');
            end
            qs = [theta0,theta1,theta2,theta3];
            
            
        
        end
        %% END LAB 3 CODE
        %% BEGIN LAB 4 CODE
        function j = jacob3001(self, qpos) 
            %JACOB3001 Calculates the jacobian of the OMX arm
            % Inputs:
            %   qpos: a [1x4] matrix composed of joint positions
            % Outputs:
            %   j: a [6x4] jacobian matrix of the robot in the given pos
            j = jacob_func(qpos); % use matlab function gotten from symbolic calculation in generate_fk
            % see generate_fk for more comments on the process
        end

        function vs = dk3001(self, qpos, qvel)
            %DK3001 Calculates the forward velocity kinematics of the OMX
            %arm
            % Inputs:
            %   qpos: a [1x4] matrix composed of joint positions
            %   qvel: a [1x4] matrix composed of joint angular velocities
            % Outputs:
            %   vs: a [6x1] matrix representing the linear and angular 
            %       velocity of the end effector in the base frame of the 
            %       robot

            % YOUR CODE HERE
            J = jacob3001(self,qpos);
            vs = (J*(qvel'));

        end
           

        % YOUR CODE HERE: Write a function atSingularity as described in
        % the lab document

        function as = atSingularity (self,j_det, threshold)
            % how do I make a boolean?

            as = (j_det < threshold);% is this a boolean?
     
        end
    %% END LAB 4 CODE
    %% BEGIN LAB 5 CODE
    function waitForStop(self) 
        pause(0.5);
        j = 0;
        %makes sure we are not recording
        while j ~= 1
            vel = measure_js(self,false,true);
            if ~all(vel(2,:) == 0)
                j = 2;
            elseif all(vel(2,:) == 0) && j == 2
                j = 1;
            end
        end
    end
    function waitForStopPos(self,pos) 
        %pause(0.5);
        j = 0;
        %disp(pos);
        %makes sure we are not recording
        while j ~= 1
            currentPos = measure_js(self,true,false);
            currentPos = currentPos(1,:);
            %disp(currentPos);
            difference = abs(currentPos-pos);
         %   disp(difference);
            threshold = 3;
            if difference(1) <= threshold && difference(2) <= threshold && difference(3) <= threshold && difference(4) <= threshold
                j = 1;
            end
        end
    end
    function blocking_js_move(self, qpos, nvargs)
        arguments
            self Robot;
            qpos double;
            nvargs.time double = 2000; %2 seconds
        end
        %BLOCKING_JS_MOVE moves the robot to a position in joint space
        %before exiting
        % Inputs:
        %   qpos: a [1x4] matrix of joint positions
        %   time: (optional): an integer representing desired travel time
        %         in seconds. Default time: 2 seconds.
        
        % YOUR CODE HERE
        % NOTE: this funciton should not exit until the robot has stopped
        % moving
        interpolate_jp(self,qpos,nvargs.time);
        waitForStopPos(self,qpos);

    end

    function blocking_ts_move(self, pos, nvargs)
        arguments
            self Robot;
            pos double;
            nvargs.time double = 2000; % 2 seconds
            nvargs.mode string = "cubic"
        end
        %BLOCKING_TS_MOVE moves the robot in a straight line in task space 
        %to the target position before exiting
        % Inputs:
        %   pos: a [1x4] matrix representing a target x, y, z, alpha
        %   time (optional): an integer representing desired travel time
        %         in seconds. Default time: 2 seconds.
        %   mode (optional): a string "cubic" or "quintic" indicating what 
        %                    type of trajectory to utilize

        % YOUR CODE HERE
        % NOTE: this funciton should not exit until the robot has stopped
        % moving
        
        % Get current position
        currentJoint = measure_js(self,true,false);
        currentJoint = currentJoint(1,:);

        opp = 128; % opp in right triangle
        adj = 24; % adjacent in right triangle
        phi = atan2d(opp,adj); % degrees
        alpha = currentJoint(2)+90-phi;
        beta = currentJoint(3) + phi;
        gamma = alpha + beta + currentJoint(4) - 90;
        % Calculate trajectory
        currentPos = fk_3001(self,currentJoint);
        currentPos = currentPos(1:3,4)';
        if nvargs.mode == "cubic"
            coeff_matrix_x = TrajGenerator.cubic_traj([currentPos(1), 0, pos(1), 0], 0, nvargs.time/1000);
            coeff_matrix_y = TrajGenerator.cubic_traj([currentPos(2), 0, pos(2), 0],0,nvargs.time/1000);
            coeff_matrix_z = TrajGenerator.cubic_traj([currentPos(3), 0, pos(3), 0],0,nvargs.time/1000);
            coeff_matrix_gamma = TrajGenerator.cubic_traj([gamma, 0, pos(4), 0],0,nvargs.time/1000);
        elseif nvargs.mode == "quintic"
            coeff_matrix_x = TrajGenerator.quinitic_traj([currentPos(1), 0, 0, pos(1), 0, 0], 0, nvargs.time/1000);
            coeff_matrix_y = TrajGenerator.quinitic_traj([currentPos(2), 0, 0, pos(2), 0, 0],0,nvargs.time/1000);
            coeff_matrix_z = TrajGenerator.quinitic_traj([currentPos(3), 0, 0, pos(3), 0, 0],0,nvargs.time/1000);
            coeff_matrix_gamma = TrajGenerator.quinitic_traj([gamma, 0, 0, pos(4), 0, 0],0,nvargs.time/1000);
        else
            error("mode not accepted, use cubic or quintic");
        end
        coeff_matrix_gamma = coeff_matrix_gamma';
        coeff_matrix_z = coeff_matrix_z';
        coeff_matrix_y = coeff_matrix_y';
        coeff_matrix_x = coeff_matrix_x';

        %%from here just copy paste, not sure about it
        tic;
        i = 0;
        eval = [];
        while toc < nvargs.time/1000
%             disp("toc")
%             disp(toc)
%             j = rem(i,50);
%             i = i +1;
%             if i == 0
%                 continue
%             end
            % Evaluate your trajectory using eval_traj
            eval_x = TrajGenerator.eval_traj(coeff_matrix_x,toc);
            eval_y = TrajGenerator.eval_traj(coeff_matrix_y,toc);
            eval_z = TrajGenerator.eval_traj(coeff_matrix_z,toc);
            eval_gamma = TrajGenerator.eval_traj(coeff_matrix_gamma ,toc);
            eval(end+1,:) = [eval_x,eval_y, eval_z, eval_gamma, toc];

            % Calculate the inverse kinematics for the current target position
            stepPos = [eval_x(1), eval_y(1), eval_z(1), eval_gamma(1)];
%             disp("current Joint")
%             currentJoint = measure_js(self,true,false);
%             currentJoint = currentJoint(1,:);
%             disp(currentJoint)
            
            stepJoint = ik3001(self, stepPos);
%             disp("step Joint")
%             disp(stepJoint)
            % Pass your target x, y, z, alpha into IK to get joint values

            % Move your robot using your method of choice

            servo_jp(self,stepJoint);
            pause(0.05);

        end
%         disp(eval);
%         disp([coeff_matrix_x; coeff_matrix_y; coeff_matrix_z;coeff_matrix_gamma]);
        %waitForStop(self);
    end

    % @@@@@@@@@@@@@@
    % YOUR CODE HERE
    % @@@@@@@@@@@@@@
    % Write a function pick_up_ball that satisfies the following
    % requirements:

    %PICK_UP_BALL picks up a ball and deposits it in the correct color bin
    % Inputs:
    %   pos: a [1x2] matrix representing the position of the ball in the XY
    %        frame of the robot
    %   color: a string indicating what color bin the ball should be placed
    %          in
    %   z_offset (optional): the z-position at which to begin the straight
    %                        vertical trajectory 
    %   z_ball (optional): the z-posiiton at which to stop the vertical 
    %                      trajectory and grasp the ball
    function pick_up = pick_up_ball(self,pos,color)
        arguments
            self Robot;
            pos double;
            color string;
        end
        % key gripper positions 
        hover_pos = [pos, 75, 90];
        ball_pos = [pos, 15, 90];
        travel_time = 1000; % 1 second

        % open Gripper
        self.writeGripper(true);
        % move gripper above selected ball, does not matter how
        self.blocking_js_move(self.ik3001(hover_pos), time=travel_time);
        % lower gripper to ball, in a straight line, as to not hit
        % surrounding balls
        self.blocking_ts_move(ball_pos, time=travel_time);
        % Close gripper to grab ball
        self.writeGripper(false);
        pause(0.5);
        % move gripper back to hover position away from surrounding balls
        self.blocking_ts_move(hover_pos, time=travel_time);
        offset = 75;
        % locations of bins
        red = [179, -135-offset, 75, 45];
        yellow = [65, -126-offset, 75, 45];
        orange = [65, 124+offset, 75 , 45];
        green = [177, 132+offset, 75, 45];
        % home before moving to bin 
%         self.blocking_js_move([0,0,0,0], time=travel_time); 
        % sorting algorithm
        if color == "red"
            self.blocking_ts_move(red, time=travel_time)
            pause(0.2)
            self.writeGripper(true);
            pause(0.2)
        elseif color == "orange"
            self.blocking_ts_move(orange, time=travel_time)
            pause(0.2)
            self.writeGripper(true);
            pause(0.2)
        elseif color == "yellow"
            self.blocking_ts_move(yellow, time=travel_time)
            pause(0.2)
            self.writeGripper(true);
            pause(0.2)
        else
            self.blocking_ts_move(green, time=travel_time)
            pause(0.2)
            self.writeGripper(true);
            pause(0.2)
        end 
        %self.blocking_js_move([0,0,0,0]); 
    end 
    end % end methods

end % end class 
