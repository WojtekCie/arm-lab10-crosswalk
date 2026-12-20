"""Pedestrians and cars from the 3D lidar -> /scene."""

import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Empty
from visualization_msgs.msg import Marker, MarkerArray

from crosswalk_interfaces.msg import Car, Pedestrian, Scene

from . import street
from .localization import Localization, pose_matrix, stamp_to_sec
from .tracking import MIN_HEIGHT, SceneTracker, visible_range

VISIBILITY_RING = 8        # the +1 deg ring: does not hit the ground within lidar range
AZIMUTH_BINS = 900


class ObjectTrackerNode(Node):
    def __init__(self):
        super().__init__('object_tracker_node')
        self.loc = Localization(self)
        self.tracker = SceneTracker()
        self.pub = self.create_publisher(Scene, '/scene', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/scene/markers', 2)
        self.create_subscription(PointCloud2, '/lidar/points', self.on_cloud,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Empty, '/crosswalk/reset', self.on_reset, 5)

    def on_reset(self, _):
        self.tracker = SceneTracker()

    def on_cloud(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        pose = self.loc.at(t)
        T_lidar = self.loc.base_to('lidar_link')
        if pose is None or T_lidar is None:
            return
        raw = read_points(msg, field_names=('x', 'y', 'z', 'ring'), skip_nans=False).reshape(-1)
        xyz = np.stack([raw['x'], raw['y'], raw['z']], axis=1).astype(float)
        good = np.isfinite(xyz).all(axis=1)
        xyz, ring = xyz[good], raw['ring'][good]
        T = pose_matrix(*pose) @ T_lidar
        world = xyz @ T[:3, :3].T + T[:3, 3]
        sensor = T[:2, 3]
        self.tracker.update(t, world, sensor)

        row = (ring == VISIBILITY_RING) & (world[:, 2] > MIN_HEIGHT)
        az = np.arctan2(xyz[row, 1], xyz[row, 0])
        ranges = np.full(AZIMUTH_BINS, np.inf)
        idx = np.round((az + math.pi) / (2 * math.pi) * AZIMUTH_BINS).astype(int) % AZIMUTH_BINS
        np.minimum.at(ranges, idx, np.hypot(xyz[row, 0], xyz[row, 1]))

        out = Scene()
        out.header.stamp, out.header.frame_id = msg.header.stamp, 'world'
        for c in self.tracker.cars:
            out.cars.append(Car(id=c.id, lane=c.lane, front=float(c.x[0]), rear=float(c.rear),
                                speed=float(c.x[1]), speed_std=float(c.speed_std),
                                accel=float(c.x[2]), hits=min(c.hits, 60000)))
        for p in self.tracker.pedestrians:
            out.pedestrians.append(Pedestrian(id=p.id, x=float(p.x[0]), y=float(p.x[1]),
                                              vx=float(p.x[2]), vy=float(p.x[3]),
                                              hits=min(p.hits, 60000)))
        out.visible_range = [visible_range(lane, sensor, pose[2], ranges, self.tracker.cars)
                             for lane in (0, 1)]
        self.pub.publish(out)
        if self.pub_markers.get_subscription_count():
            self.publish_markers(out)

    def publish_markers(self, scene):
        out = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])

        def add(ns, mid, kind, x, y, z, size, color, text=''):
            m = Marker(ns=ns, id=mid, type=kind, action=Marker.ADD, text=text)
            m.header.frame_id, m.header.stamp = 'world', scene.header.stamp
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in size)
            m.color.r, m.color.g, m.color.b, m.color.a = (float(v) for v in color)
            out.markers.append(m)

        for c in scene.cars:
            d, y = street.LANE_DIR[c.lane], street.LANE_Y[c.lane]
            length = max(1.0, c.front - c.rear)
            add('cars', c.id, Marker.CUBE, d * (c.front - length / 2), y, 0.75,
                (length, 1.9, 1.5), (1.0, 0.55, 0.1, 0.6))
            add('speeds', c.id, Marker.TEXT_VIEW_FACING, d * (c.front - length / 2), y, 2.2,
                (0, 0, 0.6), (1, 1, 1, 1), f'{c.speed * 3.6:.0f} km/h')
        for p in scene.pedestrians:
            add('pedestrians', p.id, Marker.CYLINDER, p.x, p.y, 0.9, (0.5, 0.5, 1.8), (0.2, 0.8, 1.0, 0.6))
        self.pub_markers.publish(out)


def main():
    rclpy.init()
    node = ObjectTrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
