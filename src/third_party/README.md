# Third-party ROS dependency

FLOW builds upstream [pointcloud_to_laserscan 2.0.2](https://github.com/ros-perception/pointcloud_to_laserscan/tree/2.0.2)
unchanged under BSD. FLOW packages use Apache-2.0.

```bash
cd ~/robot_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select pointcloud_to_laserscan
source install/setup.bash
```

The converter levels depth points, rejects floor returns and publishes `/scan`.
Build from the workspace root or pass `--metas ~/robot_ws/colcon.meta`.
Building locally avoids the need for administrator installation rights.
Release optimization helps prevent stale-scan stops.
