"""Robot pose in the world frame for any time stamp.

Combines T(world->odom) from /tf_static with the EKF pose (/odometry/filtered). Keeps a short
history, so that images and point clouds use the pose at measurement time, not the one "now".
"""

import math
from bisect import bisect_left
from collections import deque

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def matrix(translation, rotation):
    """4x4 matrix from ROS messages (Vector3 + Quaternion)."""
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = translation.x, translation.y, translation.z
    return T


def pose_matrix(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.0]])


class Localization:
    """Attaches to the given node. Calls on_pose(t, (x, y, yaw), v, w) after every EKF pose."""

    def __init__(self, node, on_pose=None, topic='/odometry/filtered'):
        self.on_pose = on_pose
        self.static = {}                        # frame -> (parent, T)
        self.history = deque(maxlen=90)         # about 3 s: (t, x, y, yaw) in odom
        self.anchor_count = 0
        qos = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(TFMessage, '/tf_static', self._on_static, qos)
        node.create_subscription(Odometry, topic, self._on_odom, 10)

    def _on_static(self, msg):
        for t in msg.transforms:
            if t.child_frame_id == 'odom':
                self.anchor_count += 1
            self.static[t.child_frame_id] = (t.header.frame_id,
                                             matrix(t.transform.translation, t.transform.rotation))

    def _on_odom(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        p = msg.pose.pose
        if self.history and t <= self.history[-1][0]:
            return
        self.history.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
        pose = self.world(self.history[-1][1:])
        if self.on_pose and pose is not None:
            self.on_pose(t, pose, msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def world(self, odom_pose):
        if 'odom' not in self.static:
            return None
        T = self.static['odom'][1] @ pose_matrix(*odom_pose)
        return T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0])

    def at(self, t, max_age=0.3):
        """Pose (x, y, yaw) at time t: interpolated, or extrapolated just past the end of the history."""
        h = self.history
        if len(h) < 2 or t < h[0][0] or t > h[-1][0] + max_age:
            return None
        i = min(max(1, bisect_left(h, (t,))), len(h) - 1)
        a, b = h[i - 1], h[i]
        k = (t - a[0]) / (b[0] - a[0])
        return self.world((a[1] + k * (b[1] - a[1]), a[2] + k * (b[2] - a[2]),
                           a[3] + k * wrap(b[3] - a[3])))

    def base_to(self, frame):
        """Fixed transform base_footprint -> frame (from the URDF) or None."""
        T = np.eye(4)
        while frame != 'base_footprint':
            if frame not in self.static:
                return None
            parent, step = self.static[frame]
            T, frame = step @ T, parent
        return T
