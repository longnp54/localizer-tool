# localizer-tool

A 2D lidar localizer for ROS 2 Jazzy. It tells you where a robot is on a map, using only the wheel
odometry, the lidar and a map that **you** build. It was written for the TurtleBot 4 and works with any
robot that publishes `odom`, `scan` and `tf_static`.

- **No initial pose needed.** The robot finds itself on the map from one scan, and refuses to guess when
  two places look the same.
- **No jumps.** The published pose is smooth, so a controller can use it directly.
- **Light.** Only Python and numpy; it runs on the robot's Raspberry Pi.

```mermaid
flowchart LR
  scan[/scan/] --> G[Global search<br/>at start, or when lost]
  map[(your map)] --> G
  map --> I[Scan-to-map ICP<br/>every scan]
  scan --> I
  G -- first pose --> E[Anchor EKF]
  I -- fix + confidence --> E
  odom[/odom/] --> E
  imu[/imu, optional/] -- wheel slip --> E
  E -- predicted pose --> I
  E --> P[/pose/]
  E --> T[/tf: map to odom/]
```

## Start here

| Step | Read | You get |
|---|---|---|
| 1 | [docs/01_theory.md](docs/01_theory.md) | how it works, with the equations and where each one is in the code |
| 2 | [docs/02_mapping.md](docs/02_mapping.md) | **your own map**: scan it, measure it, check it |
| 3 | [docs/03_setup.md](docs/03_setup.md) | install, first run, run as a service on the robot |
| 4 | [docs/04_tuning_troubleshooting.md](docs/04_tuning_troubleshooting.md) | reading the log, parameters, common problems |

**There is no map in this repository, on purpose.** Everybody scans and measures the room they work in.
Keep your maps outside this folder (for example `~/maps/`); `.gitignore` stops them from being committed.

## Quick start

You need Ubuntu 24.04, ROS 2 Jazzy, a robot that is already publishing, and a map from step 2.

```bash
mkdir -p ~/localizer_ws/src && cd ~/localizer_ws/src
git clone https://github.com/longnp54/localizer-tool.git
cd ~/localizer_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select tb4_localizer && source install/setup.bash

ros2 run tb4_localizer check_map ~/maps/my_room.yaml          # is the map usable? (no robot needed)
ros2 launch tb4_localizer localizer.launch.py map_yaml:=$HOME/maps/my_room.yaml namespace:=robot1
```

Leave out `namespace:=robot1` if your topics are `/odom` and `/scan`. It works when the log says
`global search (start, ...) ... -> accepted`; then read the pose from the topic `/robot1/pose`.

This repository contains only the localizer. What you use to view the map, drive the robot or plan paths is your choice:
everything that reads `pose` or the `map -> odom` transform works.

## What is in the folder

```
docs/                      theory, mapping, setup, tuning; figures/make_figures.py redraws the figures
tb4_localizer/             the ROS 2 package
  tb4_localizer/
    map_match.py           read the map, wall distance field, ICP, confidence     (no ROS)
    global_match.py        branch-and-bound global search                         (no ROS)
    anchor_ekf.py          the filter                                             (no ROS)
    localizer_node.py      the ROS node that connects the three
    check_map.py           test a map without a robot
  config/localizer.yaml    parameters
  launch/                  start it by hand
  systemd/                 the service that starts it at boot
  test/
```

Run the tests without a robot: `cd tb4_localizer && python3 -m pytest test`
