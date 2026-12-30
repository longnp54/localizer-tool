# 4. Reading the log, tuning, troubleshooting

## 1. The status line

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
| `NIS<95%` | share of fixes inside the 95 % limit | near 95 % for a tuned filter; with the defaults expect 100 % (see [theory](01_theory.md), section 8) | clearly below 95 % |

## 2. Problems

| What you see | Likely cause | What to do |
|---|---|---|
| `FileNotFoundError` at start | wrong map path, or the `.pgm` is not next to the `.yaml` | use `$HOME/...`, not `~`, in `map_yaml:=` |
| `only binary PGM (P5) maps are supported` | saved as ASCII | export again as *Raw* |
| Everything is turned against the map | the third number of `origin` in the `.yaml` is not 0 | use the map as `map_saver_cli` wrote it |
| Only `searching the map`, and no `global search` line | no `odom` or no `scan`, wrong namespace, or their time stamps differ by more than 0.25 s | `ros2 topic hz`; undock the robot; synchronize the clocks |
| `refused`, `rival` is a **number** | two places look the same | drive a little, or give the pose (`initialpose`) |
| `refused`, `on-wall` below 70 % | lidar range error, wrong or old map, many people | tape test ([02_mapping.md](02_mapping.md), section 1), then map the room again |
| Scan never fits, on a robot that is not a TurtleBot 4 | wrong `base_frame`, or `tf_static` is missing: the TurtleBot 4 laser position is used | check `ros2 topic echo --once /robot1/tf_static --qos-durability transient_local`; otherwise set `laser_offset` |
| Scan turned by a fixed angle, or mirrored | wrong laser mounting in `tf_static`, or lidar upside down | fix the robot description |
| Scan fits near the robot, not far away | range error, or heading slightly wrong | tape test |
| Pose is right standing, wrong while moving or turning | the clocks of `odom` and `scan` differ | synchronize both with NTP |
| `gated` or `icp-fail` grows after you moved the robot by hand | normal | wait: it searches again after about 2 s |
| Pose corrects itself very slowly | large correction with the output limit of 2 cm/s | normal after a small wrong start. Publish `initialpose` to set it at once |
| Pose jumps between two places | two localizers run for the same robot | `ros2 topic info -v /robot1/pose` must show one publisher |
| Each `pose` arrives several times | a network bridge repeats messages, or two localizers run | `ros2 topic info -v /robot1/pose`; restart the bridge; ignore messages with an old time stamp |
| `package 'tb4_localizer' not found` on the robot, started by hand | colcon without its ROS extension | `export AMENT_PREFIX_PATH=$HOME/localizer_ws/install/tb4_localizer:$AMENT_PREFIX_PATH` (the service does this itself) |

## 3. Parameters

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
| `ekf.sigma_xy`, `ekf.sigma_th_deg` | 0.05 m, 1.5 deg | smoother, corrects drift more slowly | follows each scan faster, noisier |
| `ekf.c_min` | 0.3 | uses only good matches | also uses poor ones |
| `ekf.rate_xy`, `ekf.rate_th_deg` | 0.02 m/s, 0.5 deg/s | corrections arrive faster | gentler for a controller. Must stay above the drift of your odometry |
| `global.min_share` | 0.7 | starts only on a very good match | more risk of a wrong start |
| `global.rival` | 0.8 | accepts places that are more alike: riskier | stricter, refuses more often |
| `global.lost_after` | 16 scans | waits longer before it searches again | reacts faster, may search without need |
| `global.enable` | true | | `false`: always needs an initial pose |

The drift constants of section 5.1 of the theory (`q_xy_m`, `q_th_m`, ...) are arguments of `AnchorEKF` in the code, with
values from TurtleBot 4 robots.
