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
            %take image of field
            img = self.camera.getImage();

            %define endpoints
            worldPoits = [
                -25,-25,0;
                250,-25,0;
                250,100,0;
                -25, 100,0];
            imagePoints = zeros(4,2);
            %for each end point, convert them into pixcel corrds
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

            masked = poly2mask(imagePoints(:,1),imagePoints(:,2),self.dim(1),self.dim(2));
            maskedImg = img;  % copy the image

            if size(img,3) == 3
                % RGB image
                maskedImg(repmat(~masked, [1 1 3])) = 0;
            else
                % Grayscale image
                maskedImg(~masked) = 0;
            end

            mask = maskedImg; 
            
            
            if self.debug == true
                figure;
                imshow(img);
                hold on;
                imshow(masked);
                scatter(imagePoints(1,1),imagePoints(1,2),250, "blue","filled");
                scatter(imagePoints(:,1),imagePoints(:,2),50, "red","filled");
                hold off;
                figure;
                imshow(maskedImg);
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
%             T = [0,1,89;
%                  1,0,-112.5;
%                  0,0,1];
%             checkerMat = [eye(2), checkerPos';
%                 0,0,1];
%             robotPos = T*checkerMat;
%             p_robot = robotPos(1:2,3)';
            offset = 15*((self.dim(1) - uvpos(2))/self.dim(1));
            xy = [checkerPos(2)+90, checkerPos(1)-112.5];
            hyp = sqrt((xy(1)^2) + (xy(2)^2));
            theta = atan2d(xy(2),xy(1));
            hyp = hyp - offset;
            p_robot = [hyp*cosd(theta), hyp*sind(theta)];

        end

        function [uv_centroids,colors] = detect_centroids(self, image, nvargs)
            arguments
                self ImageProcessor;
                image {mustBeNumeric};
                nvargs.min_size double = 20;  % chooose a value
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
            [RB, onlyBalls] = createMask(image);

            if self.debug == true
                figure; imshow(RB); title('RB mask');
                figure; imshow(onlyBalls); title('Only balls region');
            end
            
            %per-color masks
            [BM_y, onlyYellow] = detect_yellow(onlyBalls);
            [BM_o, onlyOrange] = detect_orange(onlyBalls);
            [BM_g, onlyGreen ] = detect_green(onlyBalls);
            [BM_r, onlyRed   ] = detect_red(onlyBalls);
            
            if self.debug == true
                figure; imshow(BM_r); title('Red mask');
                figure; imshow(BM_g); title('Green mask');
                figure; imshow(BM_o); title('Orange mask');
                figure; imshow(BM_y); title('Yellow mask');
            end
            
            % clean up masks 
            minBlobArea = 200;  % adjust for your scene
            BM_r = imfill(BM_r, 'holes'); BM_r = bwareaopen(BM_r, minBlobArea);
            BM_g = imfill(BM_g, 'holes'); BM_g = bwareaopen(BM_g, minBlobArea);
            BM_o = imfill(BM_o, 'holes'); BM_o = bwareaopen(BM_o, minBlobArea);
            BM_y = imfill(BM_y, 'holes'); BM_y = bwareaopen(BM_y, minBlobArea);
            
            % label connected components
            [Lr, numRed]     = bwlabel(BM_r, 8);
            [Lg, numGreen]   = bwlabel(BM_g, 8);
            [Lo, numOrange]  = bwlabel(BM_o, 8);
            [Ly, numYellow]  = bwlabel(BM_y, 8);
            
            % get region properties
            red    = regionprops("table", Lr, "Centroid","MajorAxisLength","MinorAxisLength");
            green  = regionprops("table", Lg, "Centroid","MajorAxisLength","MinorAxisLength");
            orange = regionprops("table", Lo, "Centroid","MajorAxisLength","MinorAxisLength");
            yellow = regionprops("table", Ly, "Centroid","MajorAxisLength","MinorAxisLength");
            total = regionprops("table", RB, "Centroid","MajorAxisLength","MinorAxisLength")
            

            fprintf("Detected %d red, %d green, %d orange, %d yellow.\n", numRed, numGreen, numOrange, numYellow);
            
            if self.debug == true
                figure; imshow(label2rgb(Lr)); title(sprintf("Red labels (%d objects)", numRed));
                figure; imshow(label2rgb(Lg)); title(sprintf("Green labels (%d objects)", numGreen));
                figure; imshow(label2rgb(Lo)); title(sprintf("Orange labels (%d objects)", numOrange));
                figure; imshow(label2rgb(Ly)); title(sprintf("Yellow labels (%d objects)", numYellow));
            end
            
            if self.debug == true
               
                % plot centroids + circles
                figure; 
                imshow(image); 
                hold on; 
                title('Detected centroids with colored circles');
                
                % Red
                if ~isempty(red)
                    centers = red.Centroid;
                    diameters = mean([red.MajorAxisLength red.MinorAxisLength], 2);
                    radii = diameters / 2;
                    viscircles(centers, radii, 'Color', [1 0 0], 'LineWidth', 1.5);
                    plot(centers(:,1), centers(:,2), 'ro', 'MarkerFaceColor', 'r');
                end
                
                % Green
                if ~isempty(green)
                    centers = green.Centroid;
                    diameters = mean([green.MajorAxisLength green.MinorAxisLength], 2);
                    radii = diameters / 2;
                    viscircles(centers, radii, 'Color', [0 1 0], 'LineWidth', 1.5);
                    plot(centers(:,1), centers(:,2), 'go', 'MarkerFaceColor', 'g');
                end
                
                % Orange
                if ~isempty(orange)
                    centers = orange.Centroid;
                    diameters = mean([orange.MajorAxisLength orange.MinorAxisLength], 2);
                    radii = diameters / 2;
                    viscircles(centers, radii, 'Color', [1 0.5 0], 'LineWidth', 1.5);
                    plot(centers(:,1), centers(:,2), 'o', 'Color', [1 0.5 0], 'MarkerFaceColor', [1 0.5 0]);
                end
                
                % Yellow
                if ~isempty(yellow)
                    centers = yellow.Centroid;
                    diameters = mean([yellow.MajorAxisLength yellow.MinorAxisLength], 2);
                    radii = diameters / 2;
                    viscircles(centers, radii, 'Color', [1 1 0], 'LineWidth', 1.5);
                    plot(centers(:,1), centers(:,2), 'yo', 'MarkerFaceColor', 'y');
                end
                
                legend('Red','Green','Orange','Yellow');
                hold off;
            end; 
            
            % outputs
            uv_centroids = [red.Centroid;
                            green.Centroid;
                            orange.Centroid;
                            yellow.Centroid]
            
            colors = [repmat("red",    1, height(red)), ...
                      repmat("green",  1, height(green)), ...
                      repmat("orange", 1, height(orange)), ...
                      repmat("yellow", 1, height(yellow))]
            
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
            r = 10;
            robot = 350;
            xy = zeros(size(centroids));
            ts_centroids = zeros(size(centroids));

            for i = 1:size(xy)
                xy(i,:) = image_to_robot(self, centroids(i,:));
                XY = xy(i,:);

                x_cam_dist = robot - XY(1);
                theta = atan2d(XY(2),x_cam_dist);
                hyp = sqrt((XY(2)^2)+ (x_cam_dist^2));
                micro_hyp = (r*hyp)/h;

                x_offset = micro_hyp*cosd(theta);
                y_offset = micro_hyp*sind(theta);
                real_y = XY(2)-y_offset;
                real_x = x_offset + XY(1);

                ts_centroids(i,:) = [real_x, real_y];
                %ts_centroids(i,:) = [XY(1), XY(2)];
            end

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
        %   detect_balls: the task space coordinates of all balls in the
        %              workspace with their respective color
        function [detect_balls,colors] = detect_Balls(self)
            arguments
                self ImageProcessor;
            end 
            %create the mask
            mask = self.generate_static_mask();
            %caluclate the centriods
            [cv_centroids,colors] = self.detect_centroids(mask); 
            ts_centroid = [];
            rows =size(cv_centroids);
            rows = rows(1,1);
            %for each centriod, conver to centroid in robot frame task 
            for i = 1:rows
                ts_centroid(end+1,:) = self.correct_centroids(cv_centroids(i,:));
            end
            detect_balls = ts_centroid;
            colors = colors';
    
        end
    end
end
