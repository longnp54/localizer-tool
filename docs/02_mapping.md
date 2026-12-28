# 2. Build your own map

Do this for the room **you** will drive in. Do not ask for the lab's map and do not copy one from another group.
The localizer can only be as good as the map, so you need to know how yours was made and how accurate it is.

The commands use the namespace `/robot1`. If your robot has none, leave out `namespace:=...` and write `/map`,
`/scan` instead of `/robot1/map`, `/robot1/scan`.

## 1. Check the lidar with a tape measure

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

## 2. Prepare the room

- Close the doors that will be closed later. Move boxes and chairs to where they will stay.
- Ask people to leave, or at least to stay behind the robot.
- Glass, mirrors and black shiny surfaces are invisible to the lidar. Cover them with paper at lidar height.
- Mark the starting point of the robot on the floor with tape, with an arrow for the heading. You will use it in section 5.

## 3. Scan

The localizer must **not** be running: SLAM and the localizer both publish `map -> odom`.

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

## 4. Save

Do this **before** you stop SLAM:

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_room --ros-args -r map:=/robot1/map
```

You get `my_room.pgm` (the picture) and `my_room.yaml` (cell size, origin, thresholds). Keep them together.

## 5. Measure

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

## 6. Clean (optional)

People and objects that are gone leave black dots inside the room. Open the `.pgm` in GIMP and paint them white
(value 254). Do not move walls, rotate, crop or scale the picture: the origin in the `.yaml` would no longer be right.
Export as PGM and choose **Raw**, not ASCII. Keep a copy of the original.

## 7. Check the map with the tool

```bash
ros2 run tb4_localizer check_map ~/maps/my_room.yaml
```

This places a virtual robot at 30 random positions in your map and runs the global search. Example:

```
global search from 15 places: 13 correct, 2 refused, 0 WRONG; 0.08 s each on this computer
error of the correct ones: median 0.7 cm, max 2.0 cm
OK for the automatic start.
```

| Result | Meaning |
|---|---|
| `correct` | the robot would find itself |
| `refused ... looks like (x, y, heading)` | two places look the same. The localizer waits there; drive on or give an initial pose |
| `WRONG` | it would start at a wrong place. Always give an initial pose in this map |
| `NOT USABLE` | no walls or no free space: check the thresholds and the picture |

If many positions are refused, your room is too symmetric. Put one large object in it, such as a box against a wall,
and scan again. This test uses perfect walls, so the real room is always harder.

## When to make a new map

When furniture along the walls has moved, or when `on-wall` in the log stays below about 75 % in places where it was
higher before.

Next: [03_setup.md](03_setup.md)
