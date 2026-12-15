"""Turns the slow Ping360 sweep into a motion-corrected LaserScan for SLAM, and a point cloud list for obstacle checks.
Each echo is placed in the odom frame using the vehicle pose at the time of that ping, then re-expressed from the pose at the end of the sweep.
No scan is sent to SLAM during height hold or across a depth change: on a slope the sonar sees "a wall" that stays the same distance
ahead however far you go, and SLAM would pull the position backwards. The DVL position is used there."""
import collections
import json
import math
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, String
from amrov_msgs.msg import SonarBeam
from amrov_nav import frames, sonar
from amrov_nav.nodes.util import now_s, run


class ScanNode(Node):
    def __init__(self):
        super().__init__("scan_node")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.mount = (p("mount_forward_m", 0.15), p("mount_left_m", 0.0))
        self.poses = collections.deque(maxlen=200)
        self.sweep, self.recent = sonar.Sweep(), collections.deque()
        self.create_subscription(Odometry, "/amrov/odom", self.on_odom, 20)
        self.create_subscription(SonarBeam, "/amrov/sonar/beam", self.on_beam, 100)
        self.p_scan = self.create_publisher(LaserScan, "/amrov/scan", 10)
        self.p_pts = self.create_publisher(Float32MultiArray, "/amrov/sonar/points", 10)
        self.t0 = None
        self.follow, self.heights = False, []
        self.create_subscription(String, "/amrov/guidance", lambda m: setattr(self, "follow", json.loads(m.data).get("alt_target") is not None), 10)

    def on_odom(self, o):
        q = o.pose.pose.orientation
        self.poses.append((o.pose.pose.position.x, o.pose.pose.position.y, frames.yaw_from_quat(q.x, q.y, q.z, q.w), o.header.stamp))
        self.z = o.pose.pose.position.z + 0.148                    # height of the sonar head

    def on_beam(self, b):
        if not self.poses:
            return
        x, y, yaw, stamp = self.poses[-1]
        pose, now = (x, y, yaw), now_s(self)
        rng = b.range if b.range > 0 else None
        if rng:
            self.recent.append((now, (*sonar.hit_world(pose, self.mount, b.bearing, rng), self.z)))
        while self.recent and now - self.recent[0][0] > 12.0:
            self.recent.popleft()
        if self.t0 is None:
            self.t0 = now
        self.heights.append(self.z)
        done = self.sweep.add(b.bearing, rng, pose)
        self.p_pts.publish(Float32MultiArray(data=[float(v) for _, pt in self.recent for v in pt]))
        if done is None:
            return
        level = max(self.heights) - min(self.heights) < 0.3
        self.heights = []
        if self.follow or not level:
            self.t0 = now
            return
        pts = [sonar.hit_world(p, self.mount, a, r) for a, r, p in done if r]
        ranges, inc = sonar.to_scan(sonar.deskew(pts, pose))
        s = LaserScan()
        s.header.stamp, s.header.frame_id = stamp, "base_link"       # stamp of the reference pose, so TF matches exactly
        s.angle_min, s.angle_increment = -math.pi, inc
        s.angle_max = -math.pi + inc * (len(ranges) - 1)
        s.range_min, s.range_max = 0.3, float(b.range_max) + 0.5
        s.ranges = [float(v) for v in ranges]
        s.scan_time = float(now - self.t0)
        self.t0 = now
        self.p_scan.publish(s)


def main():
    run(ScanNode)
