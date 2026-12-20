"""Records material for the video: for every overview camera frame it saves the robot camera image,
the point cloud, /scene and the server state. Runs in the container next to the simulation.

  python3 record_demo.py <folder> <number of runs>

It sends goals and resets itself. /debug/crosswalk/events is saved only for the video captions.
"""

import json
import os
import pickle
import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Empty, String

from crosswalk_interfaces.action import CrossStreet
from crosswalk_interfaces.msg import Scene, TrafficLight
from crosswalk_solution.localization import Localization, pose_matrix, stamp_to_sec


class Recorder(Node):
    def __init__(self, out):
        super().__init__('record_demo')
        self.out, self.file = out, None
        self.bridge = CvBridge()
        self.latest = {}
        self.t = 0.0
        self.count = 0
        self.loc = Localization(self, self.on_pose)
        q = QoSProfile(depth=10)
        self.create_subscription(Image, '/overview_camera/image', self.on_overview, q)
        self.create_subscription(Image, '/traffic_light/image', self.on_camera, q)
        self.create_subscription(PointCloud2, '/lidar/points', self.on_cloud, q)
        self.create_subscription(Scene, '/scene', self.on_scene, q)
        self.create_subscription(TrafficLight, '/traffic_light', self.on_light, q)
        self.create_subscription(String, '/crossing/status', lambda m: self.latest.update(status=m.data), q)
        self.create_subscription(String, '/debug/crosswalk/events', self.on_event, 50)
        self.reset = self.create_publisher(Empty, '/crosswalk/reset', 1)
        self.client = ActionClient(self, CrossStreet, '/cross_street')
        self.events = []

    def on_pose(self, t, pose, v, w):
        self.latest['pose'] = (*pose, v)
        self.t = t

    def on_camera(self, msg):
        self.latest['camera'] = cv2.imencode('.jpg', self.bridge.imgmsg_to_cv2(msg, 'bgr8'),
                                             [cv2.IMWRITE_JPEG_QUALITY, 92])[1]

    def on_cloud(self, msg):
        pose, T = self.loc.at(stamp_to_sec(msg.header.stamp)), self.loc.base_to('lidar_link')
        if pose is None or T is None:
            return
        raw = read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1)
        xyz = np.stack([raw['x'], raw['y'], raw['z']], axis=1).astype(float)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        T = pose_matrix(*pose) @ T
        w = xyz @ T[:3, :3].T + T[:3, 3]
        self.latest['cloud'] = w[(w[:, 2] > 0.1) & (np.abs(w[:, 1]) < 8) & (np.abs(w[:, 0]) < 24)].astype(np.float32)

    def on_scene(self, m):
        self.latest['cars'] = [(c.id, c.lane, c.front, c.rear, c.speed, c.accel, c.hits) for c in m.cars]
        self.latest['peds'] = [(p.x, p.y, p.vx, p.vy) for p in m.pedestrians if p.hits >= 2]
        self.latest['visible'] = list(m.visible_range)

    def on_light(self, m):
        self.latest['light'] = (m.state, m.age_min)

    def on_event(self, m):
        e = json.loads(m.data)
        self.events.append(e)
        self.latest['event'] = (self.t, e)

    def on_overview(self, msg):
        if self.file is None or 'pose' not in self.latest:
            return
        img = cv2.imencode('.jpg', self.bridge.imgmsg_to_cv2(msg, 'bgr8'), [cv2.IMWRITE_JPEG_QUALITY, 93])[1]
        pickle.dump({'t': stamp_to_sec(msg.header.stamp), 'overview': img, **self.latest}, self.file)
        self.count += 1

    def wait(self, future, limit=400.0):
        end = self.t + limit
        while not future.done() and self.t < end:
            rclpy.spin_once(self, timeout_sec=0.5)

    def run(self, attempts):
        while not self.client.server_is_ready() or self.t == 0:
            rclpy.spin_once(self, timeout_sec=0.5)
        for n in range(1, attempts + 1):
            self.reset.publish(Empty())
            end = self.t + 2.0
            while self.t < end:
                rclpy.spin_once(self, timeout_sec=0.5)
            self.events.clear()
            self.latest.pop('event', None)
            self.count = 0
            self.file = open(os.path.join(self.out, f'run_{n:02d}.pkl'), 'wb')
            t0 = self.t
            sent = self.client.send_goal_async(CrossStreet.Goal(target=Point(x=0.0, y=6.0), timeout=200.0))
            self.wait(sent)
            self.wait(sent.result().get_result_async())
            end = self.t + 1.5
            while self.t < end:
                rclpy.spin_once(self, timeout_sec=0.5)
            self.file.close()
            self.file = None
            keep = [e for e in self.events if e['type'] not in ('robot_detected',)]
            with open(os.path.join(self.out, f'run_{n:02d}.json'), 'w') as f:
                json.dump(keep, f, indent=1)
            print(n, f'{self.t - t0:.1f} s, {self.count} frames:',
                  ' '.join(e['type'] + ('=' + e['result'] if 'result' in e else '') for e in keep), flush=True)


rclpy.init()
Recorder(sys.argv[1]).run(int(sys.argv[2]))
