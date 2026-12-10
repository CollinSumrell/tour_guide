# TurtleBot 4 Tour Guide

There are two modes:

- in teaching mode the robot follows a printed ArUco marker around the room and records the map using SLAM Toolbox.
- in replay mode the robot uses the saved map and Nav2 to drive the recorded route by itself.

## Launch files

- `follow.launch.py` runs the marker tracker and the follow node together. The tracker looks for the marker in the camera feed and works out where it is relative to the robot and the follow node drives after it
- `teach.launch.py` is used to teach the robot a tour that it records. It uses slam toolbox and `follow.launch.py` and starts the route recorder.
- `replay.launch.py` is for replaying the saved tour. You launch it, then it launches all the Nav2 stuff and SLAM and all that. it uses `nav_startup` to launch a lot of the ros services it needs because those are finicky and weren't coming up on their own like they should've

## 1. Setup

Everything should be in `~/ros2_ws/src/tour_guide`, and then run the following:

```bash
source /opt/ros/jazzy/setup.bash
robot-setup.sh
```

Run the commands `robot-setup.sh` prints for your robot.

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select tour_guide
source install/setup.bash
```

you should source both of those files and do the robot-setup.sh in every new terminal.

## 2. Teach a tour

1. Put the robot at the start of the tour (dont show it the marker yet). In a terminal run:

   ```bash
   ros2 launch tour_guide teach.launch.py
   ```

2. You should then run these slam toolbox config commands (we had issues with it not mapping unless you had them; see report)

   ```bash
   ros2 lifecycle get /slam_toolbox
   ros2 lifecycle set /slam_toolbox configure
   ros2 lifecycle set /slam_toolbox activate
   ```

   If `get` already says `inactive [2]`, only run `activate`. If it says `active [3]` then you're already good and aren't having the issues we did.

3. Open RViz in another terminal. Set Fixed Frame to `map` the Map display to `/map`. Those should be the defaults though so you might not have to do that. To see what the tracker sees, add an Image panel with the topic as `/tour_guide/marker_image`. 

   ```bash
   ros2 launch turtlebot4_viz view_navigation.launch.py use_sim_time:=false
   ```

4. after that works/mapping starts you can start the tour. The tracker looks for ArUco ID `0` from `DICT_4X4_50` measuring 6.375 inches across (meaning the black part of the marker is a 6.375 in x 6.375 in square on a larger paper of whatever size), but you can change this in the code if you want

5. At the end, hide the marker (you can just raise it vertically out of frame to keep it from spinning around trying to find it). From another terminal run these (with the teach.launch.py still running):

   ```bash
   mkdir -p ~/tour_data # first time
   ros2 service call /tour_guide/save_route std_srvs/srv/Trigger '{}'
   ros2 run nav2_map_server map_saver_cli -f ~/tour_data/map
   ```

## 3. Replay the tour

1. Stop all of the running commands (the teach launch and rviz) and put the robot near the start of the tour (or somewhere on the map and it'll then find its way to the start from there if you want). In a terminal:

   ```bash
   ros2 launch tour_guide replay.launch.py
   ```

2. In RViz (same command as above in a new terminal; might take a minute to load the map after you launch rviz), use 2D Pose Estimate and click where the robot actually is on the map and drag the arrow the way it's facing

3. Wait for `Nav2 ready: you can run route_replay` in terminal 1, then start the tour in another terminal:

   ```bash
   ros2 run tour_guide route_replay
   ```

cancel with ctrl+c in all the terminals with something running to end everything