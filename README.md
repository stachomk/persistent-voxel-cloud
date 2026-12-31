# Persistent voxel cloud for ROS Noetic

A visualization map for globally registered `sensor_msgs/PointCloud2` scans. The node keeps the first measured point in each cubic voxel across all messages and republishes the complete accumulated map as a latched `PointCloud2`. The complete point record is copied, preserving fields such as intensity and normals. Incoming clouds and recordings are untouched.

## Build

```bash
cd /home/userr/Workspace/BludnyVJ/voxel_cloud_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

If your compiler cache is unwritable, run `CCACHE_DIR=/tmp/voxel_cloud_ccache catkin_make` instead.

## Run with the supplied recording

In one terminal (after the build):

```bash
source /opt/ros/noetic/setup.bash
source /home/userr/Workspace/BludnyVJ/voxel_cloud_ws/devel/setup.bash
roslaunch persistent_voxel_cloud view.launch
```

In another terminal:

```bash
source /opt/ros/noetic/setup.bash
rosbag play /home/userr/Workspace/BludnyVJ/pointlio_map.bag --topics /pointlio/cloud_registered
```

The launch file starts the filter and RViz with the voxel map already configured. The fixed frame is `camera_init`; change it in RViz if your input uses a different global frame. The map is colored by height, and you can adjust the point size or color transformer in the display settings. RViz can start before or after playback: the most recently published map is latched while the node runs. For a headless filter, use `roslaunch persistent_voxel_cloud voxel_cloud.launch` instead.

For live Point-LIO, run the launch file alongside it and use the registered point cloud topic; no rosbag playback is needed. Example custom settings:

```bash
roslaunch persistent_voxel_cloud view.launch input:=/pointlio/cloud_registered output:=/pointlio/voxel_cloud voxel_size:=0.2 publish_rate:=1.0
```

`voxel_size` is in metres and defaults to 0.2 (20 cm). `publish_rate` limits full-map updates per second and defaults to 1. The map is sent only after it changes. Both must be positive. The node uses a wall clock for publication, so it also works when simulated ROS time is paused. The output retains the timestamp of the most recent cloud that contributed a new point.

Clear the map and allow a new frame or point layout:

```bash
rosservice call /persistent_voxel_cloud/reset
```

## Important behavior

- Input coordinates must already be in one stable global frame; the node does not apply TF. It rejects clouds with a changed frame or field layout until reset. Loop-closure corrections to already stored points are not applied.
- Voxel indices use `floor(coordinate / voxel_size)`, including for negative coordinates. Invalid or non-finite coordinates are skipped; the first valid measurement wins.
- This is a persistent map for visualization, not an occupancy map: it does not remove dynamic objects, average points, or handle free-space observations. Reset it to start a new scan.
- Memory grows with the number of occupied voxels, and each update publishes the entire map. Large maps can consume substantial RAM and network bandwidth. Increase voxel size or decrease publish rate if needed. ROS PointCloud2 limits each message's row size to 4 GiB.
