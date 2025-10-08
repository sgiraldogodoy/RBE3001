classdef TrajGenerator < handle  
    methods(Static)
        % TODO: Fill in the arguments for these methods
        function coeffs = cubic_traj(q, ti,tf)
        %CUBIC_TRAJ Generates coefficients for a cubic trajectory
        % Inputs:
        %   q: a vector of [1x4] representing the position and velocity
        %   constraints
        %   t: the time in seconds that the trajectory will take
        % Outputs:
        %   coeffs: a [1x4] matrix of cubic trajectory coefficients

            % YOUR CODE HERE
            % Hint: to solve the linear system of equations b = Ax,
            %       use x = A \ b

            A = [1, ti, ti^2, ti^3;
                 0, 1,  2*(ti),  3*(ti^2);
                 1, tf, tf^2, tf^3;
                 0, 1,  2*tf,  3*(tf^2)];

            b = [q(1);
                 q(2);
                 q(3);
                 q(4)];

            coeffs = A \ b;
        end

        % TODO: Fill in the arguments for these methods
        function coeffs = quinitic_traj(q, ti,tf)
        %CUBIC_TRAJ Generates coefficients for a quintic trajectory
        % Inputs:
        %   q: a vector of [1x6] representing the position, velocity, and
        %   acceleration constraints
        %   t: the time in seconds that the trajectory will take
        % Outputs:
        %   coeffs: a [1x6] matrix of cubic trajectory coefficients

            A = [1, ti, ti^2, ti^3,  ti^4,   ti^5;
                 0, 1,  2*ti,  3*(ti^2), 4*(ti^3),  5*(ti^4);
                 0, 0,  2,    6*ti,   12*(ti^2), 20*(ti^3);
                 1, tf, tf^2, tf^3,  tf^4,   tf^5;
                 0, 1,  2*tf,  3*(tf^2), 4*(tf^3),  5*(tf^4);
                 0, 0,  2,    6*tf,   12*(tf^2), 20*(tf^3)];

            b = [q(1);
                 q(2);
                 q(3);
                 q(4);
                 q(5);
                 q(6)];

            coeffs = A \ b;
            
        end

        function state = eval_traj(coeff_mat, t) 
        %EVAL_TRAJ Evaluates multiple trajectories
        % Inputs:
        %   coeff_mat: a [nx4] or [nx6] matrix where each row is a set of
        %              cubic or quintic trajectory coefficients
        %   t: a time in seconds at which to evaluate the trajectories
        % Outputs:
        %   state: a [nx1] column vector containing the( results of 
        %          evaluating the input trajectories at time t

            %calulate the number of colums in the array
            row = size(coeff_mat);
            rows = row(1,2);
            
           
            pos = [1, t, t^2, t^3,  t^4,   t^5];

            vel = [0, 1,  2*t,  3*(t^2), 4*(t^3),  5*(t^4)];

            acc = [0, 0,  2,    6*t,   12*(t^2), 20*(t^3)];


            %if cubic, add two colums at the end for conditions for
            %acceleations
            if rows == 4
                coeff = coeff_mat;
                coeff(:,end+1) = 0;
                coeff(:,end+1) = 0;
            else 
                coeff = coeff_mat;
            end
                
            threshold = 1e-6;
            x = [dot(pos,coeff), dot(vel,coeff), dot(acc,coeff)];
%             x(abs(x)<threshold)=0;
            state = x;
            
            
        end

        function state = eval_traj2(coeff_mat, t) 
        %EVAL_TRAJ Evaluates multiple trajectories
        % Inputs:
        %   coeff_mat: a [nx4] or [nx6] matrix where each row is a set of
        %              cubic or quintic trajectory coefficients
        %   t: a time in seconds at which to evaluate the trajectories
        % Outputs:
        %   state: a [nx1] column vector containing the( results of 
        %          evaluating the input trajectories at time t

            %calulate the number of colums in the array
            col = size(coeff_mat,2);
            
           if col == 6
               pos = [1, t, t^2, t^3,  t^4,   t^5];

               vel = [0, 1,  2*t,  3*(t^2), 4*(t^3),  5*(t^4)];

               acc = [0, 0,  2,    6*t,   12*(t^2), 20*(t^3)];
           elseif col == 4
               pos = [1, t, t^2, t^3];

               vel = [0, 1,  2*t,  3*(t^2)];
           end
                
           x = [];
           for i = 1:size(coeff_mat,1)
               x(end+1,:) = dot(pos,coeff_mat(i,:));
           end
            state = x;
            
            
        end

        

        function graph = graph_traj()
        %graph_traj Generates graph given intial condditions
        % Inputs:
        %   none
        % Outputs:
        %   none
            %inital conditions
            figure();
            subplot(3,1,1);
            t0 = 1;
            tf = 2;
            q0 = pi/2;
            qf = pi/3;
            dt = 0.01;
            
            %creation of the boundary conditions
            q1 = [q0;0;qf;0];
            q2 = [q0;0;0;qf;0;0];
            
            cubic = [];
            quintic = [];

            test = [];

            coeff_mat_c = TrajGenerator.cubic_traj(q1,t0,tf);
            coeff_mat_q = TrajGenerator.quinitic_traj(q2,t0,tf);
            
            %loops over the time and cacluates the position, velocity and
            %acceleartion for the line given the boundary conditions
            time = [];

            for i = t0:dt:tf
                cubic = TrajGenerator.eval_traj(coeff_mat_c,i);
                quintic = TrajGenerator.eval_traj(coeff_mat_q,i)
                hehe = [i,cubic(:,1),cubic(:,2),cubic(:,3),quintic(:,1),quintic(:,2),quintic(:,3)];
                test(end+1,:) = hehe;
                
            end

            graph = test;

             figure()
             plot(test(:,1), test(:,2));
             hold on 
             plot(test(:,1),test(:,5));
             xlabel("Time in sec");
             ylabel("distance (m)");
             legend("cubic","quintic");
             hold off

             figure()

           
             plot(test(:,1), test(:,3));
             hold on 
             plot(test(:,1),test(:,6));
             xlabel("Time in sec");
             ylabel("velocity (m/2)");
             legend("cubic","quintic");
             hold off

             figure()
             plot(test(:,1), test(:,4));
             hold on 
             plot(test(:,1),test(:,7));
             xlabel("Time in sec");
             ylabel("accelearation (m/s^2)");
             legend("cubic","quintic");
             hold off
        end


    end
end