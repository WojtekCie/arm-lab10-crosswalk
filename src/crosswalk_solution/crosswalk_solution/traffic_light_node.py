"""Pedestrian signal state from the camera image -> /traffic_light."""

import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from crosswalk_interfaces.msg import TrafficLight

from . import street
from .light_logic import HIDDEN, LightFilter, classify_lamps
from .localization import Localization, pose_matrix, stamp_to_sec

STATES = {'UNKNOWN': TrafficLight.UNKNOWN, 'RED': TrafficLight.RED,
          'GREEN': TrafficLight.GREEN, 'BLINKING': TrafficLight.BLINKING}
COLORS = {'RED': (60, 60, 255), 'GREEN': (80, 255, 80), 'BLINKING': (0, 220, 255),
          'UNKNOWN': (200, 200, 200)}


class TrafficLightNode(Node):
    def __init__(self):
        super().__init__('traffic_light_node')
        self.loc = Localization(self)
        self.bridge = CvBridge()
        self.filter = LightFilter()
        self.K = None
        self.pub = self.create_publisher(TrafficLight, '/traffic_light', 10)
        self.pub_image = self.create_publisher(Image, '/traffic_light/image', 2)
        # RELIABLE: with BEST_EFFORT about 1/3 of the frames are lost (900 kB per message)
        qos = QoSProfile(depth=2, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 2)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos)

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)

    def project(self, pose):
        """Pixels of both lamps and the lamp radius for a robot pose, or None (out of view)."""
        T_cam = self.loc.base_to('camera_optical_frame')
        if T_cam is None or self.K is None:
            return None
        T = np.linalg.inv(pose_matrix(*pose) @ T_cam)
        pts = np.array([street.LAMP_RED + (1,), street.LAMP_GREEN + (1,)]).T
        cam = (T @ pts)[:3]
        if cam[2].min() < 0.5:
            return None
        uv = self.K @ cam
        uv = uv[:2] / uv[2]
        return uv[:, 0], uv[:, 1], self.K[0, 0] * street.LAMP_RADIUS / cam[2].mean()

    def on_image(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        pose = self.loc.at(t)
        lamps = self.project(pose) if pose is not None else None
        image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        obs = classify_lamps(image, *lamps) if lamps else HIDDEN
        state = self.filter.update(t, obs)

        out = TrafficLight()
        out.header = msg.header
        out.state = STATES[state]
        age = self.filter.age(t)
        out.age_min, out.age_max = (float(age[0]), float(age[1])) if age else (-1.0, -1.0)
        self.pub.publish(out)

        if self.pub_image.get_subscription_count():
            self.publish_debug(msg.header, image.copy(), lamps, state, age)

    def publish_debug(self, header, image, lamps, state, age):
        if lamps:
            red, green, r = lamps
            m = 2.2 * r + 2
            a = (int(min(red[0], green[0]) - m), int(red[1] - m))
            b = (int(max(red[0], green[0]) + m), int(green[1] + m))
            cv2.rectangle(image, a, b, COLORS[state], 2)
        text = state + (f' {age[0]:.1f} s' if age and not math.isnan(age[0]) and state != 'RED' else '')
        cv2.putText(image, text, (10, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5)
        cv2.putText(image, text, (10, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, COLORS[state], 2)
        out = self.bridge.cv2_to_imgmsg(image, 'bgr8')
        out.header = header
        self.pub_image.publish(out)


def main():
    rclpy.init()
    node = TrafficLightNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
