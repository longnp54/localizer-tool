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
```

## Contents

- [Quick start](#quick-start)
- [New computer: from zero to robots on the map](#new-computer-from-zero-to-robots-on-the-map)
- [Part 1. Build your own map](#part-1-build-your-own-map)
- [Part 2. Install and run](#part-2-install-and-run)
- [Part 3. Watch five robots in RViz](#part-3-watch-five-robots-in-rviz)
- [Part 4. Troubleshooting and tuning](#part-4-troubleshooting-and-tuning)
- [Part 5. Theory](#part-5-theory)

**There is no map in this repository, on purpose.** Everybody scans and measures the room they work in.
Text in angle brackets is yours to fill in (replace the brackets too):

| Placeholder | Meaning | Example |
|---|---|---|
| `<MAP_NAME>` | where to save your map, without extension | `~/maps/room_a` |
| `<MAP_YAML>` | your map file | `$HOME/maps/room_a.yaml` |
| `<ROBOT_IP>` | IP address of the robot | |

## Quick start

Ubuntu 24.04, ROS 2 Jazzy, a robot that is already publishing, and your map (Part 1).

```bash
mkdir -p ~/localizer_ws/src && cd ~/localizer_ws/src
git clone https://github.com/longnp54/localizer-tool.git
cd ~/localizer_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select tb4_localizer && source install/setup.bash

# terminal 1: the localizer of one robot
ros2 launch tb4_localizer localizer.launch.py map_yaml:=<MAP_YAML> namespace:=robot1
# terminal 2: check it on the map
ros2 launch tb4_localizer view.launch.py map_yaml:=<MAP_YAML> robots:=robot1
```

It works when the log says `global search (start, ...) ... -> accepted` and the coloured scan lies on the walls.

## New computer: from zero to robots on the map

Do the steps in this order. Check the result of each one before the next.

| Step | Do | Result you must see |
|---|---|---|
| 1 | Install ROS 2 Jazzy on Ubuntu 24.04 | `ros2 --help` works |
| 2 | Set up the laptop to robot network (below) | `ros2 topic hz /robot1/scan` prints a rate |
| 3 | Clone and build this repository (Quick start) | tests pass |
| 4 | Scan your own map (Part 1) | tape measurements agree |
| 5 | Install the localizer on each robot (Part 2, section 5) | `localizer processes: 1` |
| 6 | Watch the robots (Part 3) | coloured scans on the black walls |

### Laptop to robot network

The localizer runs on the robot, so it works without any laptop. The laptop needs the network only to install it, to
watch it and to use the pose. With the TurtleBot 4 robots of our lab the topics travel over Zenoh; follow *Phase 1* of
<https://github.com/longnp54/turtlebot4_zenoh_setup> on the new computer, then keep one terminal running:

```bash
tb                      # all robots in the list of turtlebot4_zenoh_setup/laptop/tb_all.sh
tb robot1 robot3        # or only some of them
```

In every other terminal `ros2 topic list` must now show `/robot1/scan`, `/robot1/odom`, ... Robots set up in another way
(one ROS domain over Wi-Fi) need no bridge.

## Part 1. Build your own map

Do this for the room **you** will drive in. Do not ask for the lab's map and do not copy one from another group.
The localizer can only be as good as the map, so you need to know how yours was made and how accurate it is.

The commands use the namespace `/robot1`. If your robot has none, leave out `namespace:=...` and write `/map`,
`/scan` instead of `/robot1/map`, `/robot1/scan`.

### 1. Check the lidar with a tape measure

Some lidars read several percent too long or too short. Find out before you scan.

1. Put the robot in front of a flat, empty wall, facing it squarely.
2. Measure from the **centre of the lidar** to the wall with a tape.
3. Read what the lidar says straight ahead. Save this as `~/read_range.py` and run `python3 ~/read_range.py /robot1/scan`:

```python
import math, sys
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

AHEAD = -math.pi / 2      # "straight ahead" in the laser frame: -90 deg on a TurtleBot 4, 0 on many others
rclpy.init()
node, seen = rclpy.create_node('read_range'), []

def on_scan(m):
    a = m.angle_min + m.angle_increment * np.arange(len(m.ranges))
    r = np.array(m.ranges)
    off = np.abs(np.angle(np.exp(1j * (a - AHEAD))))
    r = r[(off < math.radians(3)) & np.isfinite(r) & (r > 0)]
    if len(r):
        seen.append(np.median(r))

node.create_subscription(LaserScan, sys.argv[1], on_scan, qos_profile_sensor_data)
while len(seen) < 20:
    rclpy.spin_once(node)
print(f'{np.median(seen):.3f} m')
```

4. Repeat at five or more distances, for example 1, 2, 3, 5 and 7 m. Write both numbers down.
5. Fit the correction $r_{true} = b\,r + c\,r^2$:

```python
import numpy as np
lidar = np.array([1.01, 2.03, 3.06, 5.14, 7.27])     # replace with YOUR readings
tape  = np.array([1.00, 2.00, 3.00, 5.00, 7.00])     # replace with YOUR tape values
b, c = np.linalg.lstsq(np.stack([lidar, lidar**2], 1), tape, rcond=None)[0]
print(f'range_correction:=[0.0, {b:.4f}, {c:.5f}]')
```

What to do with the result:

- **Error below 10 cm at 5 m:** the lidar is fine for mapping. Build the map with this robot.
- **Error above 10 cm at 5 m:** build the map with a better lidar if you can. SLAM reads the raw scan, so the
  error would go into the map.
- **When you localize:** the robot that built the map normally keeps the default `[0.0, 1.0, 0.0]`, because the map
  contains the same error as its scans. For *another* robot use its own correction, and keep it only if `on-wall` in the log goes up.

This is worth the effort. On one of our robots an error of only about 5 % at 5 m was enough to drop `on-wall`
from 94 % to 65 %, and the localizer refused to start.

### 2. Prepare the room

- Close the doors that will be closed later. Move boxes and chairs to where they will stay.
- Ask people to leave, or at least to stay behind the robot.
- Glass, mirrors and black shiny surfaces are invisible to the lidar. Cover them with paper at lidar height.
- Mark the starting point of the robot on the floor with tape, with an arrow for the heading. You will use it in section 5.

### 3. Scan

```bash
sudo apt install ros-jazzy-turtlebot4-navigation ros-jazzy-nav2-map-server \
                 ros-jazzy-teleop-twist-keyboard
```

```bash
# terminal 1: SLAM
ros2 launch turtlebot4_navigation slam.launch.py namespace:=/robot1
# terminal 2: drive
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/robot1/cmd_vel \
    -p stamped:=true -p frame_id:=base_link -p speed:=0.2 -p turn:=0.4
```

Watch the topic `/robot1/map` while you drive, in any viewer you like.

(If the robot does not move, try with `-p stamped:=false`; it depends on the software version of the robot.)
On a robot that is not a TurtleBot 4, use `ros2 launch slam_toolbox online_async_launch.py`.

How to drive:

- Slowly, at most 0.2 m/s, and turn even more slowly. Fast turns are the main cause of bent maps.
- First once along all walls, then through the middle.
- **Return to the starting point** and drive a part of the route a second time. This lets SLAM recognize the place and
  remove its drift (*loop closure*).
- Watch the screen. If a wall appears twice, stop and start again. It does not get better later.

### 4. Save

Do this **before** you stop SLAM:

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f <MAP_NAME> --ros-args -r map:=/robot1/map
```

You get `<MAP_NAME>.pgm` (the picture) and `<MAP_NAME>.yaml` (cell size, origin, thresholds). Keep them together.

### 5. Measure

A map can look perfect and still have the wrong size. Compare it with the room.

1. Open the `.pgm` in an image editor that can measure, for example GIMP (*Measure* tool).
   Length in metres = pixels x `resolution` from the `.yaml` (normally 0.05).
2. Measure the same distances in the room with the tape:

| Distance | Tape (m) | Map (m) | Difference |
|---|---|---|---|
| room length | | | |
| room width | | | |
| one diagonal | | | |
| one more: door, pillar, ... | | | |

Accept the map if every difference is below **5 cm or 1 %**, whichever is larger. If length and width are right but the
diagonal is wrong, the map is bent. If everything is wrong by the same factor, the lidar is (section 1).

Look at the walls too: straight, one or two cells thick, corners square, nothing doubled.

Now put the robot back on the tape mark. Later, the localizer must report the same pose every time the robot
stands there.

### 6. Clean (optional)

People and objects that are gone leave black dots inside the room. Open the `.pgm` in GIMP and paint them white
(value 254). Do not move walls, rotate, crop or scale the picture: the origin in the `.yaml` would no longer be right.
Export as PGM and choose **Raw**, not ASCII. Keep a copy of the original.

### 7. Will the robot find itself?

At start the localizer refuses a place that looks like another one (theory, section 6.4). Look at your map: if you turn
it by 180 degrees and it looks the same, or if it is a long corridor with plain walls, this will happen. Put one large
object in the room, such as a box against a wall, and scan again, or give an initial pose at start.

Also check in the `.yaml` that the third number of `origin` is 0. The localizer ignores that rotation.

### When to make a new map

When furniture along the walls has moved, or when `on-wall` in the log stays below about 75 % in places where it was
higher before.

## Part 2. Install and run

Before you start: your map passed the measurements (Part 1).

### 1. What the robot must publish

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

### 2. Install

```bash
sudo apt install python3-numpy python3-pytest python3-colcon-common-extensions
mkdir -p ~/localizer_ws/src && cd ~/localizer_ws/src
git clone https://github.com/longnp54/localizer-tool.git
cd ~/localizer_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select tb4_localizer
source install/setup.bash                      # in every new terminal
cd src/localizer-tool/tb4_localizer && python3 -m pytest test      # all tests must pass
```

### 3. First run, on your laptop

Undock the robot first: on a TurtleBot 4 the lidar stops while it is docked.

```bash
ros2 launch tb4_localizer localizer.launch.py map_yaml:=<MAP_YAML> namespace:=robot1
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
| `range_correction` | `[0.0, 1.0, 0.0]` | lidar correction `[a, b, c]` from Part 1 (mapping), section 1 |
| `initial_pose` | `[]` | `[x, y, yaw]` in m and rad; empty means search |
| `params` | `config/localizer.yaml` | your own copy of the parameter file |

If the place is ambiguous, give the pose yourself: use `initial_pose`, or while the localizer runs publish it on
`initialpose` (here x = 1.5 m, y = 2.0 m, heading 90 degrees; `z` and `w` are the sine and cosine of half the heading):

```bash
ros2 topic pub --once /robot1/initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 1.5, y: 2.0}, orientation: {z: 0.7071, w: 0.7071}}}}"
```

An error of up to about 20 cm and 5 degrees is corrected by the next scans.

### 4. Check that the pose is right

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

### 5. Run it on the robot, as a service

This is the normal way to use it: the pose does not depend on the Wi-Fi, and the service starts at boot, restarts after a
crash and finds the robot on the map by itself. The script is written for a TurtleBot 4 with user `ubuntu`.

Do section 3 first, stop the copy on the laptop, then (replace `<ROBOT_IP>`):

```bash
ssh-copy-id ubuntu@<ROBOT_IP>            # once, so that the script can log in without a password
cd ~/localizer_ws/src/localizer-tool/deploy
./deploy_localizer.sh --install <ROBOT_IP> /robot1 <MAP_YAML>      # first time, asks the sudo password
./deploy_localizer.sh <ROBOT_IP> /robot1 <MAP_YAML>                # later: new code or a new map
```

With a known starting pose (x, y in m, yaw in rad), only if the robot stands exactly there:

```bash
./deploy_localizer.sh <ROBOT_IP> /robot1 <MAP_YAML> 2.4 1.9 -1.53
```

The lidar correction is taken from `tb4_localizer/config/robots.yaml`; when you start the localizer by hand, pass it as
`range_correction:="[a, b, c]"`.

The script copies the package and **your** map to the robot, builds there, writes the settings and starts the service. At
the end it must say `localizer processes: 1`.

| On the robot | |
|---|---|
| `~/tb4_localizer.log` | the log: `tail -f ~/tb4_localizer.log` |
| `~/tb4_localizer.env` | settings: namespace, map, range correction |
| `sudo systemctl restart tb4-localizer` | restart; also `stop`, `start`, `status` |

If the robot uses a Zenoh bridge (`zenoh-bridge.service`), the bridge restarts together with the localizer, which
interrupts Zenoh on that robot for about 3 s. Without this, the laptop receives `pose` several times.

### 6. Use the result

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
`odom` message with the same time stamp: $a = p \oplus o^{-1}$ (Part 5 (theory), section 2).

`pose` is silent until the first position is accepted. Your controller must stop the robot when no fresh pose arrives.

**Several robots:** start one localizer per robot, each with its own namespace and `range_correction`, all with the same map.

## Part 3. Watch five robots in RViz

On the laptop. Every robot runs its own localizer (Part 2), all with the same map.

```bash
sudo apt install ros-jazzy-rviz2 ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager   # once, laptop only
```

```bash
ros2 launch tb4_localizer view.launch.py map_yaml:=<MAP_YAML>                        # robot1 ... robot5
ros2 launch tb4_localizer view.launch.py map_yaml:=<MAP_YAML> robots:=robot1,robot3  # only some of them
```

Each robot has one colour: arrow, label `on-wall NN%` and its lidar points. A robot that is off or not yet localized
is not drawn. **The localization is good when the coloured points lie on the black walls**, also while the robot moves.

The toolbar has one *2D Pose Estimate* button per robot, from left to right in the order of `robots`. Click where
that robot really is and drag in its heading.

The lidar range correction of every robot is in `tb4_localizer/config/robots.yaml`. The viewer and the deploy script both
read it, so change a number only there, then build again and deploy that robot again. The numbers in the file belong to
the five robots of our lab.

### A robot does not appear

A robot is drawn only when it has a position. Look at its log: `ssh ubuntu@<ROBOT_IP> tail -5 tb4_localizer.log`.

| The log says | Meaning | What to do |
|---|---|---|
| `refused`, `rival` is a number close to `score` | two places in the room look the same from here | give the pose: *2D Pose Estimate* button of that robot, or drive it to a place with more detail |
| `refused`, `on-wall` below 70 % | the map or the lidar is wrong | Part 1, sections 1 and 5 |
| only `searching the map` | no `scan` or no `odom`; a docked TurtleBot 4 stops its lidar | undock; `ros2 topic hz` |
| `accepted` or `pose (...)` | the localizer is fine | the laptop does not receive it: is `tb` running? |
| no log file | the localizer is not installed | Part 2, section 5 |

This is common when several robots stand near the end wall of a long room. It is the intended behaviour: the localizer
waits and does not guess. After one *2D Pose Estimate* (within about 20 cm and 5 degrees) it follows the robot.

### The map looks shifted or tilted

First find out **which** of these you see:

| What you see | Cause | What to do |
|---|---|---|
| The whole map is tilted on the screen, but the scans lie on the walls | normal: the axes of a SLAM map follow the heading of the robot when mapping started | nothing |
| All scans of all robots are turned or shifted against the walls | the third number of `origin` in your map `.yaml` is not 0, or the picture was rotated, cropped or scaled after saving | use the map as `map_saver_cli` saved it |
| Walls are bent or doubled in the picture itself | SLAM drifted while mapping | scan again, slower (Part 1) |
| Near walls fit, far walls do not, for one robot | the lidar of that robot reads too long or too short | tape test and `range_correction` (Part 1, section 1) |
| One robot is completely at the wrong place | wrong start (a symmetric room) | *2D Pose Estimate* for that robot |
| Points fit when standing and smear while turning | time stamps or clocks | synchronize the clocks; `scan_time_offset` |

The filter never changes the map. It only decides where the robot is on it.

## Part 4. Troubleshooting and tuning

### 1. The status line

Printed every 10 s:

```
pose (3.694, 10.184, 77.6 deg) | c 0.95 eps 2.4 cm on-wall 88% | fixes 188 gated 0 skipped 0 icp-fail 0 | NIS<95% 100%
```

| Field | Meaning | Good | Bad |
|---|---|---|---|
| `c` | confidence of the last match | above 0.9 | below 0.8 |
| `eps` | median distance of the scan points to a wall | 2 to 3 cm | above 5 cm |
| `on-wall` | scan points closer than 10 cm to a wall | above 85 % | below 70 % |
| `fixes` | scans used | grows all the time | stands still |
| `gated` | rejected by the NIS test | 0 or a few | grows all the time |
| `skipped` | confidence too low, or scan time outside the odometry history | 0 or a few | grows all the time |
| `icp-fail` | ICP ran away or had too few points | 0 or a few | grows all the time |
| `NIS<95%` | share of fixes inside the 95 % limit | near 95 % for a tuned filter; with the defaults expect 100 % (see Part 5 (theory), section 8) | clearly below 95 % |

### 2. Problems

| What you see | Likely cause | What to do |
|---|---|---|
| `FileNotFoundError` at start | wrong map path, or the `.pgm` is not next to the `.yaml` | use `$HOME/...`, not `~`, in `map_yaml:=` |
| `only binary PGM (P5) maps are supported` | saved as ASCII | export again as *Raw* |
| Everything is turned against the map | the third number of `origin` in the `.yaml` is not 0 | use the map as `map_saver_cli` wrote it |
| Only `searching the map`, and no `global search` line | no `odom` or no `scan`, wrong namespace, or their time stamps differ by more than 0.25 s | `ros2 topic hz`; undock the robot; synchronize the clocks |
| `refused`, `rival` is a **number** | two places look the same | drive a little, or give the pose (`initialpose`) |
| `refused`, `on-wall` below 70 % | lidar range error, wrong or old map, many people | tape test (Part 1 (mapping), section 1), then map the room again |
| Scan never fits, on a robot that is not a TurtleBot 4 | wrong `base_frame`, or `tf_static` is missing: the TurtleBot 4 laser position is used | check `ros2 topic echo --once /robot1/tf_static --qos-durability transient_local`; otherwise set `laser_offset` |
| Scan turned by a fixed angle, or mirrored | wrong laser mounting in `tf_static`, or lidar upside down | fix the robot description |
| Scan fits near the robot, not far away | range error, or heading slightly wrong | tape test |
| Pose is right standing, wrong while moving or turning | the clocks of `odom` and `scan` differ | synchronize both with NTP |
| `gated` or `icp-fail` grows after you moved the robot by hand | normal | wait: it searches again after about 2 s |
| Pose corrects itself very slowly | large correction with the output limit of 2 cm/s | normal after a small wrong start. Publish `initialpose` to set it at once |
| Pose jumps between two places | two localizers run for the same robot | `ros2 topic info -v /robot1/pose` must show one publisher |
| Each `pose` arrives several times | a network bridge repeats messages, or two localizers run | `ros2 topic info -v /robot1/pose`; restart the bridge; ignore messages with an old time stamp |
| `package 'tb4_localizer' not found` on the robot, started by hand | colcon without its ROS extension | `export AMENT_PREFIX_PATH=$HOME/localizer_ws/install/tb4_localizer:$AMENT_PREFIX_PATH` (the service does this itself) |

### 3. Parameters

Copy `config/localizer.yaml`, change the copy, and start with `params:=/path/to/my.yaml`. Change **one** value at a time
and compare on the same drive. If the map or the lidar is wrong, no parameter will repair it.

To repeat the same drive as often as you want, record it once:

```bash
ros2 bag record -o ~/drive1 /robot1/odom /robot1/scan /robot1/imu /robot1/tf_static
```

Then switch the robot off (or use another `ROS_DOMAIN_ID`), start the localizer and run `ros2 bag play ~/drive1`.
Restart the localizer before each replay, because the time stamps start again.

| Parameter | Default | Higher | Lower |
|---|---|---|---|
| `scan_step` | 4 | less CPU | more points: use 1 or 2 if your lidar has 360 beams |
| `ekf.sigma_xy`, `ekf.sigma_th_deg` | 0.02 m, 0.6 deg | smoother, corrects drift more slowly | follows each scan faster, noisier |
| `ekf.c_min` | 0.3 | uses only good matches | also uses poor ones |
| `ekf.rate_xy`, `ekf.rate_th_deg` | 0.02 m/s, 0.5 deg/s | corrections arrive faster | gentler for a controller. Must stay above the drift of your odometry |
| `global.min_share` | 0.7 | starts only on a very good match | more risk of a wrong start |
| `global.rival` | 0.8 | accepts places that are more alike: riskier | stricter, refuses more often |
| `global.lost_after` | 16 scans | waits longer before it searches again | reacts faster, may search without need |
| `scan_time_offset` | -0.08 s | scan taken later | scan taken earlier; 0 = trust the stamps |
| `global.enable` | true | | `false`: always needs an initial pose |

The drift constants of section 5.1 of the theory (`q_xy_m`, `q_th_m`, ...) are arguments of `AnchorEKF` in the code, with
values from TurtleBot 4 robots.

## Part 5. Theory

All poses are 2D: $(x, y, \theta)$. The symbol $\oplus$ joins two poses ("first go to $a$, then move by $o$
as seen from $a$"):

$$a \oplus o = \begin{bmatrix} a_x + \cos a_\theta\, o_x - \sin a_\theta\, o_y \\ a_y + \sin a_\theta\, o_x + \cos a_\theta\, o_y \\ a_\theta + o_\theta \end{bmatrix}$$

(`compose` in `anchor_ekf.py`.)

### 1. The problem

The robot has two sources of information, and neither is enough alone.

| Source | Good | Bad |
|---|---|---|
| Wheel odometry (20 Hz) | smooth, fast, no delay | the error grows forever (wheel slip, wheel size) |
| Lidar scan against a map (about 8 Hz) | the error does not grow | noisy, late, and needs a rough starting guess |

The localizer uses odometry for the motion and the lidar to remove the drift.

![Odometry error grows, EKF error stays small](docs/figures/ekf_drift.png)

*Simulated with the code of this repository.*

### 2. The main idea: estimate the anchor, not the robot

Odometry reports the pose $o$ of the robot relative to the place where it was switched on. Call that place,
as a pose in the map, the **anchor** $a$. Then the robot pose in the map is

$$p = a \oplus o$$

$o$ is measured. If odometry were perfect, $a$ would be constant. Because odometry drifts, $a$ changes, but
**slowly**. So we estimate $a$. This has three advantages:

1. A slowly changing quantity is easy to filter.
2. A late scan is easy to use: compare it with the odometry *at the time of the scan*.
3. $a$ is exactly the ROS transform `map -> odom`, so a program that has $p$ and $o$ can rebuild it: $a = p \oplus o^{-1}$.

### 3. The map as a distance field

`map_match.py`, class `WallField`

The map is a grid with free, occupied and unknown cells. A **wall** cell is an occupied cell that touches a
free cell; that is the surface the lidar can see.

For every cell we compute once, at start, the distance to the nearest wall cell and which cell that is. This is
the *Euclidean distance transform* (Felzenszwalb and Huttenlocher [1]): it is exact and takes time proportional
to the number of cells. Afterwards "how far is this point from a wall?" is a table lookup, $d(x, y)$.

### 4. Matching a scan to the map

`map_match.py`, function `match`

#### 4.1 From ranges to points

Beam $k$ has range $r_k$ and angle $\alpha_k$. With the laser mounted at $(l_x, l_y, l_\theta)$ on the robot, its end
point in the robot frame is

$$b_k = \begin{bmatrix} l_x + r_k \cos(l_\theta + \alpha_k) \\ l_y + r_k \sin(l_\theta + \alpha_k) \end{bmatrix}$$

Cheap lidars have a range error that grows with distance. If you have measured it
(Part 1 (mapping), section 1), the range is corrected first: $r_{true} = a + b\,r + c\,r^2$.

#### 4.2 ICP

Iterative Closest Point (Besl and McKay [2]) starts at the pose predicted by the filter and repeats:

1. Place the points in the map using the current pose $p$.
2. For each point $q_k(p)$, look up the nearest wall point $w_k$.
3. Move $p$ to reduce the distances. This is a weighted least-squares problem with three unknowns:

$$\min_p \sum_k \omega_k \left\| q_k(p) - w_k \right\|^2, \qquad \omega_k = \frac{1}{1 + (e_k / s)^2}, \quad e_k = \|q_k - w_k\|$$

One step (Gauss-Newton) solves the 3 x 3 system $A\,\delta = -g$ with $A = \sum_k \omega_k J_k^T J_k$ and
$g = \sum_k \omega_k J_k^T (q_k - w_k)$, where $J_k$ is the derivative of $q_k$ with respect to $p$.

The weight $\omega_k$ (Cauchy weight) is what makes this usable in a real room. A person or a moved chair gives
points far from any wall; their $e_k$ is large, so their weight is close to zero. The scale $s$ starts wide (three
standard deviations of the filter's prediction, between 5 and 40 cm) so that a bad guess can still be
corrected, and shrinks to 5 cm for precision.

A result more than 0.5 m or 10 degrees away from the guess is thrown away.

![Scan before and after ICP](docs/figures/icp.png)

#### 4.3 How good is the match?

The median wall distance of the scan points at the final pose is $\varepsilon$. The **confidence** is

$$c = \max\left(0,\; 1 - \varepsilon / 0.5\,\text{m}\right)$$

The log also shows `on-wall`: the share of points closer than 10 cm to a wall.

### 5. The anchor EKF

`anchor_ekf.py`, class `AnchorEKF`

An Extended Kalman Filter keeps an estimate $a$ and its covariance $P$ (how uncertain it is).

#### 5.1 Prediction: every odometry sample

The estimate $a$ does not change, only its uncertainty grows. For a step of duration $\Delta t$, distance $\Delta s$ and
rotation $\Delta\theta$:

$$P \leftarrow P + G\,\mathrm{diag}(q_x, q_x, q_\theta)\,G^T$$

$$q_x = Q_{xy}\,\Delta t + k_{xy}\,\Delta s, \qquad q_\theta = Q_\theta\,\Delta t + k_\theta\,(\Delta s + |\Delta\theta|)$$

Drift happens at the robot, but the state is the anchor. $G$ converts between them. With
$\rho = R(a_\theta)\,(o_x, o_y)^T$, the vector from the anchor to the robot,

$$G = \begin{bmatrix} 1 & 0 & \rho_y \\ 0 & 1 & -\rho_x \\ 0 & 0 & 1 \end{bmatrix}$$

**Wheel slip.** When wheels slip, the odometry turn rate and the gyro turn rate disagree. $Q_\theta$ follows the mean
squared difference over the last 30 samples and never goes below its normal value. While slipping, the filter
trusts odometry less. This is a practical rule, not an exact noise model. Without an `imu` topic the gyro rate
counts as zero, so turning looks like slip: the filter still works, but leans more on the lidar.

#### 5.2 Correction: every matched scan

ICP gives a measured pose $z$ for the scan time $t_z$. The scan arrives 0.1 to 0.5 s late, so the filter keeps
the last 3 s of odometry and interpolates $o(t_z)$. The difference between measured and expected pose is

$$\nu = z - \left(a \oplus o(t_z)\right)$$

and the standard EKF equations follow, with $H = \partial(a \oplus o)/\partial a = G^{-1}$:

$$S = H P H^T + R, \qquad K = P H^T S^{-1}, \qquad a \leftarrow a + K\nu$$

$$P \leftarrow (I - KH)\,P\,(I - KH)^T + K R K^T$$

The last line is the *Joseph form*, which keeps $P$ symmetric and positive in floating-point arithmetic.

The measurement noise depends on the confidence:

$$R = \frac{1}{c^2}\,\mathrm{diag}(\sigma_{xy}^2,\; \sigma_{xy}^2,\; \sigma_\theta^2)$$

A poor match therefore counts less, and below $c = 0.3$ it is not used at all.

*Approximation:* the correction is applied to the current anchor although it describes the anchor at $t_z$. The
anchor moves only millimetres in that time.

#### 5.3 Rejecting wrong fixes

The *normalized innovation squared* measures how surprising a fix is:

$$\mathrm{NIS} = \nu^T S^{-1} \nu$$

If the model is right, NIS follows a chi-square distribution with 3 degrees of freedom: 95 % of the values are
below 7.8 and 99 % below 11.34. A fix above 11.34 is rejected ("gated" in the log).

#### 5.4 A smooth output

Each correction moves $a$ a little. A controller that uses the pose would react to those steps. So the
published pose follows the estimate at no more than 2 cm/s and 0.5 deg/s *on top of* the motion measured by
odometry. The limit is applied to the pose of the robot, not to the anchor: far from the odometry origin, a tiny
rotation of the anchor moves the robot a lot.

### 6. Finding the robot without a starting pose

`global_match.py`, class `GlobalMatcher`

ICP needs a guess that is roughly right. At start there is none, so we search the whole map with one scan.

#### 6.1 The score

Give each map cell the value $S = \exp(-d^2 / 2\sigma^2)$ with $\sigma = 5$ cm: 1 at a wall, almost 0 at 15 cm. The score
of a pose is the mean of $S$ over the scan points: 1 means that every point is on a wall.

![Score over the room](docs/figures/global_score.png)

There are many wrong positions with a fairly high score. An optimizer that starts at one place and climbs would
stop at one of them, which is why we search everything.

#### 6.2 The search grid

Positions: every map cell. Headings: a step small enough that the farthest scan point, at distance $d_{max}$, moves
by about one cell of size $r$ (Hess et al. [3], eq. 7):

$$\Delta\theta = \arccos\left(1 - \frac{r^2}{2\,d_{max}^2}\right)$$

For a 6 x 14 m room with 5 cm cells and $d_{max} = 8$ m this is about 30 million poses. Scoring them all is too slow.

#### 6.3 Branch and bound

Make coarser copies of the score grid, where $M_h$ holds in each cell the **maximum** of $S$ over a block of $2^h \times 2^h$
cells. The mean of $M_h$ over the scan points can never be lower than the score of any position in that block, because
the maximum of a sum is at most the sum of the maxima. It is an *upper bound* for the whole block.

1. Start with blocks of 64 x 64 cells, for every heading.
2. Compute the bound of each block.
3. If the bound is not better than the best real score found so far, drop the **whole block**.
4. Otherwise split it in four and repeat, down to single cells.

Nothing that could be the best is ever dropped, so the answer is the true optimum on the grid, not a lucky sample.
`test_branch_and_bound_is_exact` compares it with brute force. The answer is then refined with ICP.

#### 6.4 Is the answer unique?

In a rectangular room, the pose turned by 180 degrees looks the same. The best score alone does not show that.
So we search again, excluding everything within 0.5 m **and** 30 degrees of the answer, and asking only for poses
that score at least 0.8 times the best. If this second search returns nothing, it is *proven* that no such rival exists on
the grid.

The pose is accepted only if there is no rival **and** at least 70 % of the scan is on walls. Otherwise the next scan
is tried. Waiting is better than starting at the wrong place.

#### 6.5 Getting lost

If 16 scans in a row (about 2 s) give no accepted fix, for example because somebody carried the robot away, the
search runs again. It runs in the background, so `pose` never stops.

### 7. What accuracy to expect

Measured on TurtleBot 4 robots in our lab. Your room and lidar will give other numbers.

| Quantity | Result |
|---|---|
| Position error at the end of a drive, odometry only | 4 to 23 cm |
| Position error at the end of the same drive, this localizer | 1.3 to 2.3 cm |
| Global search on recorded scans | 346 of 346 correct, median error 0.6 cm |
| Time for one global search on the robot's Raspberry Pi | about 1.5 s |

### 8. Limits

- **Flat world.** No ramps, and the lidar must be mounted level and the right way up.
- **The map must be true.** An error in the map becomes an error in the pose.
- **Long plain corridors.** Nothing in the scan tells the robot how far along it is. Along the corridor, trust only
  the odometry there. The confidence $c$ does **not** show this problem, because all points are still on walls.
- **The published covariance is not the real accuracy.** The noise values are still larger than the scatter of the ICP
  fixes on our recordings, so NIS stays well below its expected value and the NIS gate only catches large errors.
- **Scan and odometry time stamps.** On our TurtleBot 4 robots the scan stamps are about 80 ms later than the odometry
  they belong to. `scan_time_offset: -0.08` corrects it; measure again on other hardware.
- **No scan de-skewing.** The points of one scan are treated as taken at the same moment.
- **Large changes.** Moved cabinets or a crowd reduce `on-wall`. If more than about a third of the scan is not on
  the map, scan the room again.

### References

1. P. Felzenszwalb, D. Huttenlocher, "Distance Transforms of Sampled Functions", *Theory of Computing*, 2012.
2. P. Besl, N. McKay, "A Method for Registration of 3-D Shapes", *IEEE TPAMI*, 1992.
3. W. Hess, D. Kohler, H. Rapp, D. Andor, "Real-Time Loop Closure in 2D LIDAR SLAM", *ICRA*, 2016.
4. E. Olson, "Real-Time Correlative Scan Matching", *ICRA*, 2009.
5. S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005 (EKF localization).

## What is in the repository

```
tb4_localizer/             the ROS 2 package
  tb4_localizer/
    anchor_ekf.py          the filter                                             (no ROS)
    map_match.py           read the map, wall distance field, ICP, confidence     (no ROS)
    global_match.py        branch-and-bound global search                         (no ROS)
    localizer_node.py      the ROS node that connects the three
    viewer.py              draws up to five robots for RViz
  config/localizer.yaml    parameters
  config/robots.yaml       lidar range correction of each robot
  launch/                  localizer.launch.py, view.launch.py
  test/                    cd tb4_localizer && python3 -m pytest test
deploy/                    deploy script and the service that starts it at boot
docs/figures/              the figures and the script that draws them
```
