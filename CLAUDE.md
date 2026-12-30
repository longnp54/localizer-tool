# Instructions for coding agents

This repository is a 2D lidar localizer for ROS 2 Jazzy (TurtleBot 4). `README.md` is the full manual: theory, mapping,
installation, viewer, troubleshooting. Read the part you need before acting. You are helping a student set it up and
use it, so explain what each command does and let them see the result.

## Ask the student first (never guess)

- IP address and namespace of each robot (`/robot1`, ...). Check: `ssh ubuntu@<IP> grep ROBOT_NAMESPACE /etc/turtlebot4/setup.bash`
- The path of **their own** map (`<MAP_YAML>`). No map is in this repository. If they have none, go through README Part 1.
  Do not copy a map that you find on a robot.

## Order of work

Follow the table "New computer: from zero to robots on the map" in the README. One robot first; the others only when the
first one shows its scan on the walls in the viewer.

## Commands

```bash
colcon build --packages-select tb4_localizer                      # in this folder (no separate workspace), then source install/setup.bash
cd tb4_localizer && python3 -m pytest test                        # no robot needed
deploy/deploy_localizer.sh [--install] <ROBOT_IP> /robot1 <MAP_YAML>   # --install asks the sudo password: the student types it
ros2 launch tb4_localizer view.launch.py map_yaml:=<MAP_YAML>     # up to five robots
ssh ubuntu@<ROBOT_IP> tail -20 tb4_localizer.log                  # read this before changing anything
```

## Safety rules

- Do not publish `cmd_vel`, dock, undock or otherwise move a robot unless the student asks for it at that moment.
- Do not reboot a robot and do not restart `turtlebot4.service` to diagnose a problem. Read the logs first.
- Do not call `/<ns>/start_motor` while the lidar is spinning: it crashes the lidar driver.
- `sudo` on a robot: show the command and let the student run it.
- Run only one localizer per robot. Check with `ros2 topic info -v /robot1/pose` (one publisher).

## Facts that save time

- The robot is drawn only after it has a position. `refused ... rival <number>` in the log means the room looks the same
  in two places: use *2D Pose Estimate*, do not lower `global.rival` or `global.min_share` to force a start.
- Lidar corrections live only in `tb4_localizer/config/robots.yaml` (values of the lab's five robots; ask before reusing them
  for other robots).
- A map copied to the robot is not updated by itself: after changing the map, deploy again, and give the viewer the same file.
- Far walls not fitting for one robot usually means a lidar range error (README Part 1, section 1).
- The filter (`anchor_ekf.py`), the matching (`map_match.py`) and the global search (`global_match.py`) are plain numpy
  without ROS. Change them only with a test.
- Never commit maps, IP addresses or passwords.
