function sort_balls(imgP,robot)
%PICKBALLSUP Summary of this function goes here
%   Detailed explanation goes here
disp("place balls on field")
disp("press any key to start")
pause();
while true
    %move robot to home positon
    robot.blocking_js_move([0,0,0,-90]);
    %get the centriod ball positions
    [balls, colors] = imgP.detect_Balls();
    %loop thoguh and places ball in respectable positions
    for i = 1:size(balls,1)
        robot.pick_up_ball(balls(i,:),colors(i));
    end
    disp("10 seconds to put more balls on field")
    pause(5);
    disp("5 seconds left!!!!!!!!!!!!!")
    pause(5);

end
end

