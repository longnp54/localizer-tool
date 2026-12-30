# 1. Theory

All poses are 2D: $(x, y, \theta)$. The symbol $\oplus$ joins two poses ("first go to $a$, then move by $o$
as seen from $a$"):

$$a \oplus o = \begin{bmatrix} a_x + \cos a_\theta\, o_x - \sin a_\theta\, o_y \\ a_y + \sin a_\theta\, o_x + \cos a_\theta\, o_y \\ a_\theta + o_\theta \end{bmatrix}$$

(`compose` in `anchor_ekf.py`.)

## 1. The problem

The robot has two sources of information, and neither is enough alone.

| Source | Good | Bad |
|---|---|---|
| Wheel odometry (20 Hz) | smooth, fast, no delay | the error grows forever (wheel slip, wheel size) |
| Lidar scan against a map (about 8 Hz) | the error does not grow | noisy, late, and needs a rough starting guess |

The localizer uses odometry for the motion and the lidar to remove the drift.

![Odometry error grows, EKF error stays small](figures/ekf_drift.png)

*Simulated with the code of this repository.*

## 2. The main idea: estimate the anchor, not the robot

Odometry reports the pose $o$ of the robot relative to the place where it was switched on. Call that place,
as a pose in the map, the **anchor** $a$. Then the robot pose in the map is

$$p = a \oplus o$$

$o$ is measured. If odometry were perfect, $a$ would be constant. Because odometry drifts, $a$ changes, but
**slowly**. So we estimate $a$. This has three advantages:

1. A slowly changing quantity is easy to filter.
2. A late scan is easy to use: compare it with the odometry *at the time of the scan*.
3. $a$ is exactly the ROS transform `map -> odom`, so a program that has $p$ and $o$ can rebuild it: $a = p \oplus o^{-1}$.

## 3. The map as a distance field

`map_match.py`, class `WallField`

The map is a grid with free, occupied and unknown cells. A **wall** cell is an occupied cell that touches a
free cell; that is the surface the lidar can see.

For every cell we compute once, at start, the distance to the nearest wall cell and which cell that is. This is
the *Euclidean distance transform* (Felzenszwalb and Huttenlocher [1]): it is exact and takes time proportional
to the number of cells. Afterwards "how far is this point from a wall?" is a table lookup, $d(x, y)$.

## 4. Matching a scan to the map

`map_match.py`, function `match`

### 4.1 From ranges to points

Beam $k$ has range $r_k$ and angle $\alpha_k$. With the laser mounted at $(l_x, l_y, l_\theta)$ on the robot, its end
point in the robot frame is

$$b_k = \begin{bmatrix} l_x + r_k \cos(l_\theta + \alpha_k) \\ l_y + r_k \sin(l_\theta + \alpha_k) \end{bmatrix}$$

Cheap lidars have a range error that grows with distance. If you have measured it
([02_mapping.md](02_mapping.md), section 1), the range is corrected first: $r_{true} = a + b\,r + c\,r^2$.

### 4.2 ICP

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

![Scan before and after ICP](figures/icp.png)

### 4.3 How good is the match?

The median wall distance of the scan points at the final pose is $\varepsilon$. The **confidence** is

$$c = \max\left(0,\; 1 - \varepsilon / 0.5\,\text{m}\right)$$

The log also shows `on-wall`: the share of points closer than 10 cm to a wall.

## 5. The anchor EKF

`anchor_ekf.py`, class `AnchorEKF`

An Extended Kalman Filter keeps an estimate $a$ and its covariance $P$ (how uncertain it is).

### 5.1 Prediction: every odometry sample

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

### 5.2 Correction: every matched scan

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

### 5.3 Rejecting wrong fixes

The *normalized innovation squared* measures how surprising a fix is:

$$\mathrm{NIS} = \nu^T S^{-1} \nu$$

If the model is right, NIS follows a chi-square distribution with 3 degrees of freedom: 95 % of the values are
below 7.8 and 99 % below 11.34. A fix above 11.34 is rejected ("gated" in the log).

### 5.4 A smooth output

Each correction moves $a$ a little. A controller that uses the pose would react to those steps. So the
published pose follows the estimate at no more than 2 cm/s and 0.5 deg/s *on top of* the motion measured by
odometry. The limit is applied to the pose of the robot, not to the anchor: far from the odometry origin, a tiny
rotation of the anchor moves the robot a lot.

## 6. Finding the robot without a starting pose

`global_match.py`, class `GlobalMatcher`

ICP needs a guess that is roughly right. At start there is none, so we search the whole map with one scan.

### 6.1 The score

Give each map cell the value $S = \exp(-d^2 / 2\sigma^2)$ with $\sigma = 5$ cm: 1 at a wall, almost 0 at 15 cm. The score
of a pose is the mean of $S$ over the scan points: 1 means that every point is on a wall.

![Score over the room](figures/global_score.png)

There are many wrong positions with a fairly high score. An optimizer that starts at one place and climbs would
stop at one of them, which is why we search everything.

### 6.2 The search grid

Positions: every map cell. Headings: a step small enough that the farthest scan point, at distance $d_{max}$, moves
by about one cell of size $r$ (Hess et al. [3], eq. 7):

$$\Delta\theta = \arccos\left(1 - \frac{r^2}{2\,d_{max}^2}\right)$$

For a 6 x 14 m room with 5 cm cells and $d_{max} = 8$ m this is about 30 million poses. Scoring them all is too slow.

### 6.3 Branch and bound

Make coarser copies of the score grid, where $M_h$ holds in each cell the **maximum** of $S$ over a block of $2^h \times 2^h$
cells. The mean of $M_h$ over the scan points can never be lower than the score of any position in that block, because
the maximum of a sum is at most the sum of the maxima. It is an *upper bound* for the whole block.

1. Start with blocks of 64 x 64 cells, for every heading.
2. Compute the bound of each block.
3. If the bound is not better than the best real score found so far, drop the **whole block**.
4. Otherwise split it in four and repeat, down to single cells.

Nothing that could be the best is ever dropped, so the answer is the true optimum on the grid, not a lucky sample.
`test_branch_and_bound_is_exact` compares it with brute force. The answer is then refined with ICP.

### 6.4 Is the answer unique?

In a rectangular room, the pose turned by 180 degrees looks the same. The best score alone does not show that.
So we search again, excluding everything within 0.5 m **and** 30 degrees of the answer, and asking only for poses
that score at least 0.8 times the best. If this second search returns nothing, it is *proven* that no such rival exists on
the grid.

The pose is accepted only if there is no rival **and** at least 70 % of the scan is on walls. Otherwise the next scan
is tried. Waiting is better than starting at the wrong place.

### 6.5 Getting lost

If 16 scans in a row (about 2 s) give no accepted fix, for example because somebody carried the robot away, the
search runs again. It runs in the background, so `pose` never stops.

## 7. What accuracy to expect

Measured on TurtleBot 4 robots in our lab. Your room and lidar will give other numbers.

| Quantity | Result |
|---|---|
| Position error at the end of a drive, odometry only | 4 to 23 cm |
| Position error at the end of the same drive, this localizer | 1.3 to 2.3 cm |
| Global search on recorded scans | 346 of 346 correct, median error 0.6 cm |
| Time for one global search on the robot's Raspberry Pi | about 1.5 s |

## 8. Limits

- **Flat world.** No ramps, and the lidar must be mounted level and the right way up.
- **The map must be true.** An error in the map becomes an error in the pose.
- **Long plain corridors.** Nothing in the scan tells the robot how far along it is. Along the corridor, trust only
  the odometry there. The confidence $c$ does **not** show this problem, because all points are still on walls.
- **The default noise is deliberately large.** $\sigma_{xy} = 5$ cm and $\sigma_\theta = 1.5$ deg are well above the scatter of the
  ICP fixes on our recordings, so NIS stays far below its expected value (the median was about 0.002, a tuned filter
  gives about 2.4). The pose is still good, but do not read the published covariance as the real accuracy, and the NIS
  gate only catches large errors.
- **Scan and odometry time stamps.** On our TurtleBot 4 robots the two differ by about 90 ms. The localizer does not
  correct this; it shows only while turning, as a few tenths of a degree.
- **No scan de-skewing.** The points of one scan are treated as taken at the same moment.
- **Large changes.** Moved cabinets or a crowd reduce `on-wall`. If more than about a third of the scan is not on
  the map, scan the room again.

## References

1. P. Felzenszwalb, D. Huttenlocher, "Distance Transforms of Sampled Functions", *Theory of Computing*, 2012.
2. P. Besl, N. McKay, "A Method for Registration of 3-D Shapes", *IEEE TPAMI*, 1992.
3. W. Hess, D. Kohler, H. Rapp, D. Andor, "Real-Time Loop Closure in 2D LIDAR SLAM", *ICRA*, 2016.
4. E. Olson, "Real-Time Correlative Scan Matching", *ICRA*, 2009.
5. S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005 (EKF localization).
