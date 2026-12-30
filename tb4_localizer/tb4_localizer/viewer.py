"""RViz helper for several robots: draws each robot and its lidar points in the `map` frame.

It needs no TF between the robots: for every namespace it reads <ns>/pose, <ns>/scan, <ns>/tf_static and
<ns>/localizer/stats, and publishes
  viewer/<ns>/scan   sensor_msgs/PointCloud2  the scan placed on the map with the pose at the scan time
  viewer/robots      visualization_msgs/MarkerArray  an arrow and a label (name, on-wall %) per robot
Good localization = the coloured points lie on the black walls.
Parameters: robots, range_correction.<ns> = [a, b, c], scan_time_offset.
"""
import math
import signal
from bisect import bisect_left
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, TransformStamped
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import ColorRGBA, Float64MultiArray
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from tb4_localizer.anchor_ekf import compose, wrap

COLORS = [(230, 60, 60), (40, 130, 230), (30, 170, 90), (240, 140, 30), (150, 80, 200)]


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def pose_at(hist, t):
    """Pose at time t from [(t, (x, y, yaw))], oldest first; None outside the history."""
    if not hist or t < hist[0][0] or t > hist[-1][0] + 0.25:
        return None
    i = bisect_left(hist, t, key=lambda h: h[0])
    if i >= len(hist):
        return hist[-1][1]
    if i == 0:
        return hist[0][1]
    (t0, a), (t1, b) = hist[i - 1], hist[i]
    w = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
    return np.array([a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1]), wrap(a[2] + w * wrap(b[2] - a[2]))])


class Robot:
    def __init__(self, node, name, index):
        self.name, self.index = name, index
        self.color = COLORS[index % len(COLORS)]
        self.hist = deque(maxlen=60)
        self.offset = np.array([-0.04, 0.0, math.pi / 2])   # TurtleBot 4, until tf_static arrives
        self.tf = {}
        self.share = float('nan')
        self.seen = None                                     # laptop time of the last pose
        self.rc = node.declare_parameter(f'range_correction.{name}', [0.0, 1.0, 0.0]).value
        self.cloud = node.create_publisher(PointCloud2, f'viewer/{name}/scan', 5)
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(PoseWithCovarianceStamped, f'{name}/pose', self.on_pose, 10)
        node.create_subscription(LaserScan, f'{name}/scan', self.on_scan, qos_profile_sensor_data)
        node.create_subscription(TFMessage, f'{name}/tf_static', self.on_tf, latched)
        node.create_subscription(Float64MultiArray, f'{name}/localizer/stats', self.on_stats, 10)
        self.node = node

    def on_pose(self, m):
        p = m.pose.pose
        t = stamp_s(m.header.stamp)
        if self.hist and t <= self.hist[-1][0]:
            if t > self.hist[-1][0] - 5.0:
                return                                       # repeated message
            self.hist.clear()                                # restarted bag or robot clock
        self.hist.append((t, np.array([p.position.x, p.position.y, yaw_of(p.orientation)])))
        self.seen = self.node.get_clock().now()

    def on_tf(self, m):
        for t in m.transforms:
            tr = t.transform
            self.tf[t.child_frame_id.split('/')[-1]] = (
                t.header.frame_id.split('/')[-1],
                np.array([tr.translation.x, tr.translation.y, yaw_of(tr.rotation)]))

    def on_stats(self, m):
        self.share = m.data[2]

    def laser_offset(self, frame):
        chain, f = [], frame.split('/')[-1]
        while f in self.tf and f != 'base_link':
            parent, o = self.tf[f]
            chain.append(o)
            f = parent
        if f != 'base_link':
            return self.offset
        p = np.zeros(3)
        for o in reversed(chain):
            p = compose(p, o)
        return p

    def on_scan(self, m):
        pose = pose_at(self.hist, stamp_s(m.header.stamp) + self.node.time_offset)
        if pose is None:
            return
        a, b, c = self.rc
        r = np.asarray(m.ranges, float)
        ang = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
        r, ang = a + b * r[ok] + c * r[ok] ** 2, ang[ok]
        laser = compose(pose, self.laser_offset(m.header.frame_id))
        xyz = np.zeros((len(r), 3), np.float32)
        xyz[:, 0] = laser[0] + r * np.cos(laser[2] + ang)
        xyz[:, 1] = laser[1] + r * np.sin(laser[2] + ang)
        out = PointCloud2(height=1, width=len(r), point_step=12, row_step=12 * len(r), is_dense=True,
                          data=xyz.tobytes())
        out.header.frame_id = 'map'                          # stamp 0: RViz needs no TF
        out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        self.cloud.publish(out)

    def markers(self):
        if self.seen is None or (self.node.get_clock().now() - self.seen).nanoseconds > 3e9:
            return [Marker(ns=self.name, id=i, action=Marker.DELETE) for i in (0, 1)]
        x, y, th = self.hist[-1][1]
        color = ColorRGBA(r=self.color[0] / 255, g=self.color[1] / 255, b=self.color[2] / 255, a=1.0)
        arrow = Marker(ns=self.name, id=0, type=Marker.ARROW, color=color)
        arrow.points = [Point(x=float(x), y=float(y), z=0.1),
                        Point(x=float(x + 0.35 * math.cos(th)), y=float(y + 0.35 * math.sin(th)), z=0.1)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.08, 0.16, 0.12
        text = Marker(ns=self.name, id=1, type=Marker.TEXT_VIEW_FACING, color=color)
        text.pose.position.x, text.pose.position.y, text.pose.position.z = float(x), float(y - 0.25), 0.3
        text.scale.z = 0.18
        text.text = self.name + ('' if math.isnan(self.share) else f'\non-wall:{self.share * 100:.0f}%')
        for m in (arrow, text):
            m.header.frame_id = 'map'
        return [arrow, text]


class Viewer(Node):
    def __init__(self):
        super().__init__('localizer_viewer')
        names = self.declare_parameter('robots', ['robot1', 'robot2', 'robot3', 'robot4', 'robot5']).value
        self.time_offset = float(self.declare_parameter('scan_time_offset', -0.08).value)
        self.robots = [Robot(self, n, i) for i, n in enumerate(names)]
        self.pub = self.create_publisher(MarkerArray, 'viewer/robots', 5)
        self.static = StaticTransformBroadcaster(self)       # only so that RViz knows the frame `map`
        t = TransformStamped(child_frame_id='viewer')
        t.header.frame_id = 'map'
        self.static.sendTransform(t)
        self.create_timer(0.2, self.draw)

    def draw(self):
        self.pub.publish(MarkerArray(markers=[m for r in self.robots for m in r.markers()]))


def main(args=None):
    signal.signal(signal.SIGINT, signal.SIG_IGN)     # Ctrl-C only shuts rclpy down, as in localizer_node
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.ALL)
    node = Viewer()
    try:
        rclpy.spin(node)
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        rclpy.try_shutdown()             # the process ends here: no need to destroy the node piece by piece
