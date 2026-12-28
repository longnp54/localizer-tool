# 3. Install and run

Before you start: your map passed `check_map` ([02_mapping.md](02_mapping.md)).

## 1. What the robot must publish

| Topic | Type | Needed | Notes |
|---|---|---|---|
| `odom` | `nav_msgs/Odometry` | yes | about 20 Hz |
| `scan` | `sensor_msgs/LaserScan` | yes | 5 to 12 Hz |
| `tf_static` | `tf2_msgs/TFMessage` | yes | contains `base_link` to the laser frame |
| `imu` | `sensor_msgs/Imu` | recommended | turn rate, detects wheel slip |

```bash
ros2 topic hz /robot1/odom
ros2 topic hz /robot1/scan
```

**Clocks.** The filter matches scan and odometry by their time stamps. On a TurtleBot 4 they come from two computers
(the Create 3 base and the Raspberry Pi), so both must be synchronized by NTP. An offset of 0.1 s at 0.3 m/s is an error of 3 cm.

## 2. Install

```bash
sudo apt install python3-numpy python3-pytest python3-colcon-common-extensions
mkdir -p ~/localizer_ws/src && cd ~/localizer_ws/src
git clone https://github.com/longnp54/localizer-tool.git
cd ~/localizer_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select tb4_localizer
source install/setup.bash                      # in every new terminal
cd src/localizer-tool/tb4_localizer && python3 -m pytest test      # all tests must pass
```

## 3. First run, on your laptop

Undock the robot first: on a TurtleBot 4 the lidar stops while it is docked. Stop SLAM, AMCL and Nav2 localization,
because only one program may publish `map -> odom`.

```bash
ros2 launch tb4_localizer localizer.launch.py map_yaml:=$HOME/maps/my_room.yaml namespace:=robot1
```

The log should show:

```
global search (start, 0.4 s): (3.693, 10.182, 77.7 deg) on-wall 94% score 0.747 rival -inf -> accepted
pose (3.694, 10.184, 77.6 deg) | c 0.95 eps 2.4 cm on-wall 88% | fixes 188 gated 0 skipped 0 icp-fail 0 | NIS<95% 100%
```

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `map_yaml` | required | your map |
| `namespace` | empty | robot namespace |
| `range_correction` | `[0.0, 1.0, 0.0]` | lidar correction `[a, b, c]` from [02_mapping.md](02_mapping.md), section 1 |
| `initial_pose` | `[]` | `[x, y, yaw]` in m and rad; empty means search |
| `params` | `config/localizer.yaml` | your own copy of the parameter file |

If the place is ambiguous, give the pose yourself: use `initial_pose`, or while the localizer runs publish it on
`initialpose` (here x = 1.5 m, y = 2.0 m, heading 90 degrees; `z` and `w` are the sine and cosine of half the heading):

```bash
ros2 topic pub --once /robot1/initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 1.5, y: 2.0}, orientation: {z: 0.7071, w: 0.7071}}}}"
```

An error of up to about 20 cm and 5 degrees is corrected by the next scans.

## 4. Check that the pose is right

Do this once for every new map. A log full of good numbers is not a proof.

1. **Look.** `on-wall` in the log must stay above 85 % while the robot stands, drives and turns. If you use a viewer that
   shows the map and the scan together, the scan must lie on the walls.
2. **Repeat.** Place the robot on the tape mark from the mapping, note `ros2 topic echo --once /robot1/pose --field pose.pose`,
   drive around, come back, read again. Expect a few centimetres, including your own placement error.
3. **Measure.** Drive a straight line, measure the distance on the floor with the tape and compare it with the difference
   of the two poses.
4. **Restart.** Restart the localizer somewhere else in the room. It must be accepted at the correct place.
5. **Get lost.** Lift the robot, put it down 2 m away. After a few seconds the log must show `global search (lost, ...)`
   and `accepted`.

## 5. Run it on the robot, as a service

On the robot, the pose does not depend on the Wi-Fi. Do section 3 first. Example for a TurtleBot 4 with user `ubuntu`;
replace `ROBOT_IP`:

```bash
# on the laptop: copy the package and YOUR map
ssh ubuntu@ROBOT_IP 'mkdir -p ~/localizer_ws/src ~/maps'
rsync -a --exclude __pycache__ --exclude .pytest_cache \
      ~/localizer_ws/src/localizer-tool/tb4_localizer ubuntu@ROBOT_IP:localizer_ws/src/
rsync -a ~/maps/my_room.yaml ~/maps/my_room.pgm ubuntu@ROBOT_IP:maps/
```

```bash
# on the robot (ssh ubuntu@ROBOT_IP)
cd ~/localizer_ws && source /etc/turtlebot4/setup.bash
colcon build --packages-select tb4_localizer && source install/local_setup.bash
export AMENT_PREFIX_PATH=$HOME/localizer_ws/install/tb4_localizer:$AMENT_PREFIX_PATH   # see the note
ros2 launch tb4_localizer localizer.launch.py map_yaml:=$HOME/maps/my_room.yaml namespace:=robot1
```

Note: `colcon` on the robot may be installed without its ROS extension. Then `ros2 launch` says
`package 'tb4_localizer' not found`; the `export` line fixes that and does no harm otherwise.

Do not run a second copy on the laptop at the same time.

### Install the service

It starts at boot, restarts after a crash and finds the robot on the map by itself.

```bash
# on the robot
cat > ~/localizer.env <<'END'
NS=robot1
MAP=/home/ubuntu/maps/my_room.yaml
RC="[0.0, 1.0, 0.0]"
END
sudo cp ~/localizer_ws/src/tb4_localizer/systemd/tb4-localizer.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now tb4-localizer.service
journalctl -u tb4-localizer -f          # the log
```

After you change the map, the settings or the code (build again): `sudo systemctl restart tb4-localizer`.

## 6. Use the result

| Output | Type | Use |
|---|---|---|
| `pose` | `geometry_msgs/PoseWithCovarianceStamped` | the robot in the `map` frame, at the odometry rate and with its time stamp |
| `tf` | `map -> odom` | everything that uses TF |
| `localizer/fix` | `geometry_msgs/PoseWithCovarianceStamped` | the raw ICP result of each scan, noisier than `pose` |
| `localizer/stats` | `std_msgs/Float64MultiArray` | `[c, eps, on-wall share, NIS, accepted, gated, skipped, icp_fail]`, every second |

A minimal reader:

```python
import math
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

def on_pose(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    print(f'x {p.x:.3f}  y {p.y:.3f}  yaw {math.degrees(2 * math.atan2(q.z, q.w)):.1f} deg')

rclpy.init()
node = rclpy.create_node('pose_reader')
node.create_subscription(PoseWithCovarianceStamped, '/robot1/pose', on_pose, 10)
rclpy.spin(node)
```

`pose` is silent until the first position is accepted. Your controller must stop the robot when no fresh pose arrives.

**Several robots:** start one localizer per robot, each with its own namespace and `range_correction`, all with the same map.

Next: [04_tuning_troubleshooting.md](04_tuning_troubleshooting.md)
