# bison_perception

Single-node ROS 2 (Python) perception + planning stack for Bison Vision using an Arducam ToF camera.

## Topics

- `/map` (`nav_msgs/OccupancyGrid`, 1 Hz): 100x100 grid, 0.05 m/cell, frame `map`
- `/depth/points` (`sensor_msgs/PointCloud2`): ToF point cloud for RViz, frame `map`
- `/ugv/path` (`nav_msgs/Path`): A* path from center to goal, frame `map`
- `/debug/markers` (`visualization_msgs/MarkerArray`): start/goal/path markers, frame `map`

## Build (on the Pi)

```bash
source /opt/ros/jazzy/setup.bash
cd ~/Bison_Vision/ros2_ws
colcon build --packages-select bison_perception
source install/setup.bash
```

## Run (on the Pi)

Run the node directly:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Bison_Vision/ros2_ws/install/setup.bash
ros2 run bison_perception tof_planner_node
```

Or via launch file:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Bison_Vision/ros2_ws/install/setup.bash
ros2 launch bison_perception tof_planner.launch.py
```

## RViz2 (remote machine on same network)

You can run RViz2 on your Mac (or another machine) and visualize the live data over DDS.

1. Set the same domain on both machines:

```bash
export ROS_DOMAIN_ID=0
```

2. Ensure the Pi and your RViz machine can see each other over the network (multicast/UDP allowed).

3. Launch RViz2 on the remote machine.

4. RViz2 setup:
   - Set **Fixed Frame** to `map`
   - Add displays:
     - **Map** → Topic `/map`
     - **PointCloud2** → Topic `/depth/points`
     - **Path** → Topic `/ugv/path`
     - **MarkerArray** → Topic `/debug/markers`

5. Expected view:
   - A gray/white occupancy grid (5 m x 5 m)
   - A point cloud of detected returns above ground
   - A planned path (and markers) from the center toward the goal

