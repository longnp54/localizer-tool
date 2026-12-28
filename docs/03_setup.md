# 3. Install and run

Before you start: your map passed the measurements ([02_mapping.md](02_mapping.md)).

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

Undock the robot first: on a TurtleBot 4 the lidar stops while it is docked.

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
| `namespace` | required | robot namespace, for example `robot1` |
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

This is the normal way to use it: the pose does not depend on the Wi-Fi, and the service starts at boot, restarts after a
crash and finds the robot on the map by itself. The script is written for a TurtleBot 4 with user `ubuntu`.

Do section 3 first, stop the copy on the laptop, then (replace `ROBOT_IP`):

```bash
ssh-copy-id ubuntu@ROBOT_IP            # once, so that the script can log in without a password
cd ~/localizer_ws/src/localizer-tool/deploy
./deploy_localizer.sh --install ROBOT_IP /robot1 ~/maps/my_room.yaml      # first time, asks the sudo password
./deploy_localizer.sh ROBOT_IP /robot1 ~/maps/my_room.yaml                # later: new code or a new map
```

With a lidar correction and a known starting pose (x, y in m, yaw in rad):

```bash
RC="[0.0, 0.9943, -0.0043]" ./deploy_localizer.sh ROBOT_IP /robot1 ~/maps/my_room.yaml 2.4 1.9 -1.53
```

The script copies the package and **your** map to the robot, builds there, writes the settings and starts the service. At
the end it must say `localizer processes: 1`.

| On the robot | |
|---|---|
| `~/tb4_localizer.log` | the log: `tail -f ~/tb4_localizer.log` |
| `~/tb4_localizer.env` | settings: namespace, map, range correction |
| `sudo systemctl restart tb4-localizer` | restart; also `stop`, `start`, `status` |

If the robot uses a Zenoh bridge (`zenoh-bridge.service`), the bridge restarts together with the localizer, which
interrupts Zenoh on that robot for about 3 s. Without this, the laptop receives `pose` several times.

## 6. Use the result

| Output | Type | Use |
|---|---|---|
| `pose` | `geometry_msgs/PoseWithCovarianceStamped` | the robot in the `map` frame, at the odometry rate and with its time stamp |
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

The localizer does not publish a `map -> odom` transform. If one of your programs needs it, compute it from `pose` and the
`odom` message with the same time stamp: $a = p \oplus o^{-1}$ ([theory](01_theory.md), section 2).

`pose` is silent until the first position is accepted. Your controller must stop the robot when no fresh pose arrives.

**Several robots:** start one localizer per robot, each with its own namespace and `range_correction`, all with the same map.

Next: [04_tuning_troubleshooting.md](04_tuning_troubleshooting.md)
