#!/usr/bin/env python3
"""Localizer node: odometry + scan-to-map ICP -> anchor EKF -> pose, and the map -> odom transform.

Runs on the robot or on a laptop, in the robot namespace (e.g. /robot1) or without one.

  in   odom (20 Hz), imu (slip-adaptive Q_theta), scan (~8 Hz), tf_static (base -> laser offset),
       initialpose (optional, sets the pose by hand)
  out  pose            PoseWithCovarianceStamped in map, stamp = odom stamp, every odom sample
       tf              map -> odom (publish_tf), same stamp
       localizer/fix   the ICP fix of every scan (for logs)
       localizer/stats Float64MultiArray [c, eps, share, nis, accepted, gated, skipped, icp_fail]

Start without a pose: branch-and-bound global search on a scan (global_match.py), in a background thread
so `pose` never stalls; accepted only if unambiguous (no pose > 0.5 m / 30 deg away scores >= `global.rival`
x the best) and >= `global.min_share` of the scan lies on walls, else the next scan is tried.
`initial_pose` / `initialpose` override it. After `global.lost_after` scans in a row without an accepted
fix the search runs again (robot carried away, wrong initialpose).
Scan ranges get the robot's range_correction before matching.
"""
import math
import signal
import threading

import numpy as np
import rclpy
import rclpy.executors
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

from tb4_localizer.anchor_ekf import AnchorEKF, compose, wrap
from tb4_localizer.global_match import GlobalMatcher
from tb4_localizer.map_match import WallField, match, read_map


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Localizer(Node):
    def __init__(self):
        super().__init__('localizer')
        p = self.declare_parameter
        p('map_yaml', '')
        p('range_correction', [0.0, 1.0, 0.0])
        p('laser_offset', [-0.04, 0.0, math.pi / 2])   # TB4 standard; replaced by tf_static if seen
        p('base_frame', 'base_link')
        p('map_frame', 'map')
        p('publish_tf', True)                          # map -> odom; off if another node publishes it
        p('scan_step', 4)
        p('initial_pose', [0.0])                       # [x, y, yaw] in the map, or [0] = global search
        p('ekf.sigma_xy', 0.05)
        p('ekf.sigma_th_deg', 1.5)
        p('ekf.c_min', 0.3)
        p('ekf.rate_xy', 0.02)
        p('ekf.rate_th_deg', 0.5)
        p('global.enable', True)
        p('global.min_share', 0.7)
        p('global.rival', 0.8)
        p('global.lost_after', 16)
        g = lambda n: self.get_parameter(n).value
        if not g('map_yaml'):
            raise ValueError('map_yaml is required')
        cells, res, ox, oy = read_map(g('map_yaml'))
        self.field = WallField(cells, res, ox, oy)
        self.glob = GlobalMatcher(cells, res, ox, oy, field=self.field) if g('global.enable') else None
        self.min_share, self.rival = float(g('global.min_share')), float(g('global.rival'))
        self.lost_after, self.bad = int(g('global.lost_after')), 0
        self.job, self.result = None, None              # background global search (~1.5 s on the Pi)
        self.rc = [float(v) for v in g('range_correction')]
        self.offset = np.array([float(v) for v in g('laser_offset')])
        self.offset_from_tf = False
        self.base = g('base_frame')
        self.map_frame = g('map_frame')
        self.tf_out = TransformBroadcaster(self) if g('publish_tf') else None
        self.step = int(g('scan_step'))
        self.ekf = AnchorEKF(sigma_xy=g('ekf.sigma_xy'), sigma_th=math.radians(g('ekf.sigma_th_deg')),
                             c_min=g('ekf.c_min'), rate_xy=g('ekf.rate_xy'),
                             rate_th=math.radians(g('ekf.rate_th_deg')))
        self.init_pose = [float(v) for v in g('initial_pose')]
        self.w_imu = 0.0
        self.icp_fail = 0
        self.last = (float('nan'),) * 4
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'pose', 10)
        self.fix_pub = self.create_publisher(PoseWithCovarianceStamped, 'localizer/fix', 10)
        self.stats_pub = self.create_publisher(Float64MultiArray, 'localizer/stats', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.on_initial, 10)
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_sub = self.create_subscription(TFMessage, 'tf_static', self.on_tf_static, latched)
        self.static = {}
        self.create_timer(1.0, self.publish_stats)
        self.create_timer(10.0, self.log_status)
        self.get_logger().info(f'map {g("map_yaml")}, range_correction {self.rc}; '
                               + (f'initial pose {self.init_pose}' if len(self.init_pose) == 3 else
                                  'global search on the next scan' if self.glob else 'waiting for initialpose'))

    # ------------------------------------------------------------ inputs
    def on_tf_static(self, msg):
        for t in msg.transforms:
            tr = t.transform
            self.static[t.child_frame_id.split('/')[-1]] = (
                t.header.frame_id.split('/')[-1],
                np.array([tr.translation.x, tr.translation.y, yaw_of(tr.rotation)]))

    def laser_offset(self, frame):
        frame = frame.split('/')[-1]
        chain, f = [], frame
        while f in self.static and f != self.base:
            parent, o = self.static[f]
            chain.append(o)
            f = parent
        if f != self.base:
            return None
        p = np.zeros(3)
        for o in reversed(chain):
            p = compose(p, o)
        return p

    def on_imu(self, msg):
        self.w_imu = msg.angular_velocity.z

    def on_odom(self, msg):
        t = stamp_s(msg.header.stamp)
        o = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_of(msg.pose.pose.orientation))
        if not self.ekf.ready and len(self.init_pose) == 3:
            self.ekf.odom(t, o)
            self.ekf.measure(t, self.init_pose, confidence=1.0)
            self.init_pose = []
        self.ekf.odom(t, o)
        self.ekf.gyro_gap(msg.twist.twist.angular.z, self.w_imu)
        p = self.ekf.pose()
        if p is not None:
            self.pose_pub.publish(self.pose_msg(msg.header.stamp, p, self.ekf.pose_cov()))
            if self.tf_out is not None:                # the rate-limited anchor IS map -> odom
                a, m = self.ekf.a_out, TransformStamped()
                m.header.stamp, m.header.frame_id = msg.header.stamp, self.map_frame
                m.child_frame_id = msg.header.frame_id
                m.transform.translation.x, m.transform.translation.y = float(a[0]), float(a[1])
                m.transform.rotation.z, m.transform.rotation.w = math.sin(a[2] / 2), math.cos(a[2] / 2)
                self.tf_out.sendTransform(m)

    def on_initial(self, msg):
        z = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_of(msg.pose.pose.orientation))
        if not self.ekf.hist:
            self.init_pose = list(z)
            return
        t = self.ekf.hist[-1][0]
        self.ekf.a = None                              # restart from this pose
        self.ekf.measure(t, z, confidence=1.0)
        self.get_logger().info(f'initial pose set: ({z[0]:.3f}, {z[1]:.3f}, {math.degrees(z[2]):.1f} deg)')

    def on_scan(self, msg):
        if self.result is not None:
            self.apply_global(*self.result)
            self.result = None
        r = np.asarray(msg.ranges, float)
        a, b, c = self.rc
        ok = np.isfinite(r) & (r > 0.0)
        r[ok] = a + b * r[ok] + c * r[ok] ** 2
        t = stamp_s(msg.header.stamp)
        o = self.ekf.odom_at(t)
        if o is None or (not self.ekf.ready and (self.glob is None or len(self.init_pose) == 3)):
            return
        off = self.laser_offset(msg.header.frame_id)
        if off is not None:
            self.offset = off
            if not self.offset_from_tf:
                self.offset_from_tf = True
                self.get_logger().info(f'laser offset from tf_static: ({off[0]:.3f}, {off[1]:.3f}, '
                                       f'{math.degrees(off[2]):.1f} deg)')
        elif not self.offset_from_tf:
            self.get_logger().warn(f'no tf_static {self.base} -> {msg.header.frame_id} yet: using the '
                                   f'laser_offset parameter {self.offset.tolist()}',
                                   throttle_duration_sec=10.0)
        if not self.ekf.ready:
            self.global_fix(t, r, msg, 'start')
            return
        cov = self.ekf.pose_cov()                     # ICP scale from 3 sigma of the prediction
        f_start = min(0.4, max(0.05, 3.0 * math.sqrt(max(cov[0, 0], cov[1, 1]))))
        p, cc, eps, share = match(self.field, r, msg.angle_min, msg.angle_increment, self.offset,
                                  compose(self.ekf.a, o), r_min=max(0.3, msg.range_min),
                                  r_max=min(12.0, msg.range_max), step=self.step, f_start=f_start)
        if p is None:
            self.icp_fail += 1
            self.lost_check(t, r, msg)
            return
        if self.ekf.measure(t, p, confidence=cc):
            self.bad = 0
        else:
            self.lost_check(t, r, msg)
        self.last = (cc, eps, share, self.ekf.nis)
        sx = self.ekf.sigma[0] / max(cc, 1e-3)
        st = self.ekf.sigma[1] / max(cc, 1e-3)
        self.fix_pub.publish(self.pose_msg(msg.header.stamp, p, np.diag([sx * sx, sx * sx, st * st])))

    def lost_check(self, t, r, msg):
        self.bad += 1
        if self.glob is not None and self.bad >= self.lost_after:
            self.bad = 0
            self.global_fix(t, r, msg, 'lost')

    def global_fix(self, t, r, msg, why):
        """Start a branch-and-bound search on this scan in a background thread (odom keeps flowing,
        so /pose does not stall); the result is applied by the next scan callback."""
        if self.job is not None and self.job.is_alive():
            return
        args = (r.copy(), msg.angle_min, msg.angle_increment, self.offset.copy())

        def run():
            self.result = (t, why, self.glob.localize(*args, rival=self.rival))
        self.job = threading.Thread(target=run, daemon=True)
        self.job.start()

    def apply_global(self, t, why, g):
        """(Re)start the EKF at the global pose if it is unambiguous."""
        if why == 'start' and self.ekf.ready:           # initialpose / initial_pose came first: keep it
            return
        p = g['pose']
        text = (f'global search ({why}, {g["seconds"]:.1f} s): ' + ('no pose' if p is None else
                f'({p[0]:.3f}, {p[1]:.3f}, {math.degrees(p[2]):.1f} deg) on-wall {g["share"] * 100:.0f}% '
                f'score {g["score"]:.3f} rival {g["score2"]:.3f}'))
        if p is None or g['share'] < self.min_share or np.isfinite(g['score2']):
            self.get_logger().warn(text + ' -> refused (ambiguous or poor), next scan / initialpose')
            return
        if self.ekf.ready:
            o = self.ekf.odom_at(t)
            if o is not None:
                q = compose(self.ekf.a, o)
                if math.hypot(p[0] - q[0], p[1] - q[1]) < 0.15 and abs(wrap(p[2] - q[2])) < math.radians(5):
                    self.get_logger().info(text + ' -> agrees with the EKF, kept')
                    return
        if self.ekf.odom_at(t) is None:
            self.get_logger().warn(text + ' -> scan too old for the odom history, next scan')
            return
        self.ekf.a = None
        self.ekf.measure(t, p, confidence=max(g['c'], self.ekf.c_min))
        self.get_logger().info(text + ' -> accepted')

    # ------------------------------------------------------------ outputs
    def pose_msg(self, stamp, p, cov3):
        m = PoseWithCovarianceStamped()
        m.header.stamp = stamp
        m.header.frame_id = self.map_frame
        m.pose.pose.position.x, m.pose.pose.position.y = float(p[0]), float(p[1])
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
        cov = [0.0] * 36
        for i, k in enumerate((0, 1, 5)):
            for j, l in enumerate((0, 1, 5)):
                cov[6 * k + l] = float(cov3[i, j])
        m.pose.covariance = cov
        return m

    def publish_stats(self):
        e = self.ekf
        self.stats_pub.publish(Float64MultiArray(data=[*map(float, self.last), float(e.accepted),
                                                       float(e.rejected), float(e.skipped), float(self.icp_fail)]))

    def log_status(self):
        e = self.ekf
        if not e.ready:
            self.get_logger().info('searching the map' if self.glob and len(self.init_pose) != 3
                                   else 'waiting for initialpose')
            return
        c, eps, share, _ = self.last
        p = e.pose()
        self.get_logger().info(f'pose ({p[0]:.3f}, {p[1]:.3f}, {math.degrees(p[2]):.1f} deg) | c {c:.2f} '
                               f'eps {eps * 100:.1f} cm on-wall {share * 100:.0f}% | fixes {e.accepted} gated '
                               f'{e.rejected} skipped {e.skipped} icp-fail {self.icp_fail} | '
                               f'NIS<95% {e.nis_share() * 100:.0f}%')


def main(args=None):
    # Ctrl-C / SIGTERM only shut the rclpy context down, which ends spin(). Python's KeyboardInterrupt is
    # switched off: raised inside the C++ EventsExecutor it aborts the process instead of stopping it.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.ALL)
    node = Localizer()
    # EventsExecutor: ~3.7x less CPU than the default executor on the Pi (wait sets are not rebuilt for
    # each of the ~60 messages per second; measured: 26 % -> 7 % of one core, odom + imu only).
    try:
        from rclpy.experimental import EventsExecutor
        executor = EventsExecutor()
    except ImportError:
        executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
