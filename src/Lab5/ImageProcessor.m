classdef ImageProcessor < handle
    properties 
        camera;  % The Camera object for this image processor
        % @@@@@@@@@@@@@@
        % YOUR CODE HERE
        % @@@@@@@@@@@@@@
        % What other attributes does an ImageProcessor need?
        dim;
        debug logical;

    end

    methods
        % @@@@@@
        % README: nvargs
        % @@@@@@
        % Throughout this file and the new functions in Robot.m, you will
        % see "nvargs" a lot. This stands for Name Value ARGuments. These
        % are much like kwargs in Python.

        % To pass a name-value argument to a function, run
        % function_name(position_arg1, position_arg2, name=value). Position 
        % arguments (like all the arguments you've used so far in this
        % course) always go before name value args. 

        % Name value arguments should always have a default value. This is
        % defined in the "arguments" field. If you don't pass a certain
        % name value argument to a function, it gets set as the default
        % value.

        % You can access the value of a name value argument via
        % "nvargs.argument_name"
        function self = ImageProcessor(nvargs)
            arguments
                nvargs.debug logical = false;
            end
            self.camera = Camera();  % Instantiate a Camera object
            % @@@@@@@@@@@@@@
            % YOUR CODE HERE
            % @@@@@@@@@@@@@@
            % What else does image processor need to do when it is
            % instantiated? Are there any values you want to calculate once
            % to reuse again later?
            self.debug = nvargs.debug;
            self.dim = size(self.camera.getImage());
        end

        function mask = generate_static_mask(self, nvargs)
            arguments
                self ImageProcessor;
                nvargs.margin double = 10; % TODO: choose a default
            end
            %GENERATE_STATIC_MASK produces a binary mask that leaves only
            %the checkerboard and surrounding area visible
            % Inputs: 
            %   margin (optional): a number (what units?) indicating how
            %                      far from the edge of the checkerboard 
            %                      to keep in the mask
            % Outputs:
            %   mask: a binary mask that blacks out everything except a
            %         region of interest around the checkerboard

            % If self.debug == true, this function should capture a
            % picture, apply the mask, and display it

            % Note: poly2mask is a very helpful tool for this part
            % https://www.mathworks.com/help/images/ref/poly2mask.html

            % Note2: Camera.m offers a method for finding checkerboard
            % points. This includes the corners, which may be helpful...

            % might want to look into worldToImage

            worldPoits = [
                -25,-25,0;
                250,-25,0;
                250,100,0;
                -25, 100,0];
            imagePoints = zeros(4,2);
            for i = 1:size(worldPoits,1)
                imagePoints(i,:) = worldToImage(self.camera.cam_IS, self.camera.cam_R, self.camera.cam_T,worldPoits(i,:));
            end
            imagePoints(1,1) = imagePoints(1,1)-nvargs.margin;
            imagePoints(1,2) = imagePoints(1,2)-nvargs.margin;
            imagePoints(2,1) = imagePoints(2,1)+nvargs.margin;
            imagePoints(2,2) = imagePoints(2,2)-nvargs.margin;
            imagePoints(4,1) = imagePoints(4,1)-nvargs.margin;
            imagePoints(4,2) = imagePoints(4,2)+nvargs.margin;
            imagePoints(3,1) = imagePoints(3,1)+nvargs.margin;
            imagePoints(3,2) = imagePoints(3,2)+nvargs.margin;

            mask = poly2mask(imagePoints(:,1),imagePoints(:,2),self.dim(1),self.dim(2));

            if self.debug == true
                img = self.camera.getImage();
                figure;
                imshow(img);
                hold on;
                imshow(mask);
                scatter(imagePoints(:,1),imagePoints(:,2),50, "red","filled");
                hold off;
            end
        end

        function p_robot = image_to_robot(self, uvpos)
            %IMAGE_TO_ROBOT transforms a point on the image to the
            %corresponding point in the frame of the robot
            % Inputs:
            %   uvpos: a [1x2] matrix representing an image (u, v) 
            %          coordinate
            % Outputs:
            %   p_robot: a [1x2] matrix representing the transformation of
            %            the input uvpos into the robot's base frame

            % YOUR CODE HERE
            
            checkerPos = pointsToWorld(self.camera.cam_IS, self.camera.cam_R, self.camera.cam_T, uvpos);
            T = [0,1,89;
                 1,0,-112.5;
                 0,0,1];
            checkerMat = [eye(2), checkerPos';
                0,0,1];
            robotPos = T*checkerMat;
            p_robot = robotPos(1:2,3)';
        end

        function uv_centroids = detect_centroids(self, image, nvargs)
            arguments
                self ImageProcessor;
                image matrix;
                nvargs.min_size int = 10000000;  % chooose a value
            end
            %DETECT_CENTROIDS detects the centroids of binary blobs of
            %large enough size
            % Iputs: 
            %   Image: an image of the environment that has already been
            %          masked for the environment and to isolate a single 
            %          color
            %   min_size (optional): the minimum size of a blob to consider
            %                        a ball
            % Outputs: 
            %   colors: a [1xn] matrix of strings indicating the color of
            %           the ball at each detected centroid
            %   uv_centroids: a [nx2] matrix of coordinates of valid
            %                 centroids in image coordinates

            % If self.debug == true, this function should display the image
            % that was passed to it with colored circles on it marking the
            % balls

            % If self.debug == true, this function should display the image
            % that was passed to it with each color mask applied
            % individually (4 figures total for this part).

            % YOUR CODE HERE

            % Hint: bwlabel will be very helpful in this function
            % https://www.mathworks.com/help/images/ref/bwlabel.html

            % Hint: regionprops will also be very helpful
            % https://www.mathworks.com/help/images/ref/regionprops.html

        end

        function ts_centroids = correct_centroids(self, centroids, nvargs)
            arguments
                self ImageProcessor;
                centroids double;
                nvargs.ball_z = 175;  % TODO: Pick a good value
            end
            %CORRECT_CENTROIDS transforms image coordinate centroids into
            %task-space coordinates for the ball
            % Inputs: 
            %   centroids: a [nx2] array of centroids in image coordinates
            %   ball_z (optional): how high the center of the ball is in
            %                      millimeters

            % YOUR CODE HERE

            % Hint: similar triangles

            % Hint2: imageToWorld will be helpful here
            h = 175;
            r = 12.5;
            robot = 345;
            centroids = centroids;

            xy = image_to_robot(self, centroids);

            x_cam_dist = robot - xy(1,1);
            y = xy(1,2);

            real_x = (x_cam_dist*r)/h;
            real_y = (y*r)/h;

            ts_centroids = [real_x, real_y];

        end

        % @@@@@@@@@@@@@@
        % YOUR CODE HERE
        % @@@@@@@@@@@@@@
        % Write a function that acquires an image, returns the
        % coordinates of the balls in the task space of the robot. Satisfy
        % the following requiremetns.
        
        %DETECT_BALLS finds the task space coordinates of all balls on the
        %checkerboard
        % Outputs:
        %   ts_coords: the task space coordinates of all balls in the
        %              workspace
    end

end
