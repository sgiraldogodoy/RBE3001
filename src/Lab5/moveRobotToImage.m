function moveRobotToImage(robot,imgP, uv)

p_robot = imgP.image_to_robot(uv);

joints = robot.ik3001([p_robot, 20, 90]);

robot.interpolate_jp(joints, 3000);

end
