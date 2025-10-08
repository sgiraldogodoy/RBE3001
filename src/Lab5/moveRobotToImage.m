function moveRobotToImage(robot,imgP, uv)

p_robot = imgP.correct_centroids(uv);

joints = robot.ik3001([p_robot, 20, 95]);
expectedPosition = robot.fk_3001(joints);

robot.interpolate_jp(joints, 3000);

robot.waitForStop();
pos = robot.measure_js(true,false);

pos = pos(1,:);
taskPosition = fk_3001(robot,pos);

disp("joints");
disp(joints);
disp("expectedPosition");
disp(expectedPosition);
disp("pos");
disp(pos);
disp("taskPosition");
disp(taskPosition);
end
