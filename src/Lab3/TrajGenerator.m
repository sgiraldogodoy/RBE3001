classdef TrajGenerator < handle  
    methods(Static)
        % TODO: Fill in the arguments for these methods
        function coeffs = cubic_traj(q, t)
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
            t0 = 0;
            tf = t;

            A = [1, t0, t0^2, t0^3;
                 0, 1,  2*(t0),  3*(t0^2);
                 1, tf, tf^2, tf^3;
                 0, 1,  2*tf,  3*(tf^2)];

            b = [q(1);
                 q(2);
                 q(3);
                 q(4)];

            coeffs = A \ b;
        end

        % TODO: Fill in the arguments for these methods
        function coeffs = quinitic_traj(q, t)
        %CUBIC_TRAJ Generates coefficients for a quintic trajectory
        % Inputs:
        %   q: a vector of [1x6] representing the position, velocity, and
        %   acceleration constraints
        %   t: the time in seconds that the trajectory will take
        % Outputs:
        %   coeffs: a [1x6] matrix of cubic trajectory coefficients
            ti = 0;
            tf = t;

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
            rows = size(coeff_mat,2);
            
            A = zeros(1,rows);
            
            for i = 0:rows-1
                A(i+1) = t^i;
            end

            state = coeff_mat * A'; % A is originally a horizontal matrix, the ' makes it a virtical matrix to get a [nx1] answer

        end
    end
end