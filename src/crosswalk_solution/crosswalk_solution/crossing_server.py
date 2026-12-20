"""Action server /cross_street: the state machine and the only source of /cmd_vel.

The control loop has no clock of its own: it runs after every EKF pose (30 Hz of simulation
time), so it behaves the same when the simulation slows down.
"""

import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty, String

from crosswalk_interfaces.action import CrossStreet
from crosswalk_interfaces.msg import Scene, TrafficLight

from . import crossing_policy as policy
from . import pedestrian_avoidance as avoid
from . import street
from .localization import Localization, stamp_to_sec, wrap

LIGHT_NAMES = {TrafficLight.UNKNOWN: 'UNKNOWN', TrafficLight.RED: 'RED',
               TrafficLight.GREEN: 'GREEN', TrafficLight.BLINKING: 'BLINKING'}
IDLE, APPROACH, WAIT, CROSS, DEPART = 'IDLE', 'APPROACH', 'WAITING', 'CROSSING', 'DEPARTING'
NORTH = math.pi / 2
STALE = 0.5              # [s] older lidar data is not good enough to enter the road


class CrossingServer(Node):
    def __init__(self):
        super().__init__('crossing_server')
        self.p = policy.Params()
        for name, value in vars(self.p).items():
            setattr(self.p, name, self.declare_parameter(name, value).value)
        # full = complete solution. Baselines for comparison:
        # naive = green, so go, without looking at cars;
        # look = check for cars before entering, then go without changing the decision (no refuge, no retreat)
        self.mode = self.declare_parameter('mode', 'full').value
        self.lane_x = self.declare_parameter('lane_x', 1.0).value

        self.lock = threading.Lock()
        self.state, self.target = IDLE, None
        self.scene, self.scene_t = None, -1.0
        self.light, self.light_t, self.light_age = 'UNKNOWN', -1.0, None
        self.pose, self.v, self.t = None, 0.0, 0.0
        self.v_cmd = 0.0
        self.x_lane = self.lane_x
        self.ped_speed = self.p.v_max
        self.maneuver = ''
        self.wait_point = None
        self.stats = {}
        self.done = threading.Event()
        self.last_pose_wall = time.monotonic()

        group = ReentrantCallbackGroup()
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 5)
        self.status = self.create_publisher(String, '/crossing/status', 5)
        self.set_pose = self.create_publisher(PoseWithCovarianceStamped, '/set_pose', 5)
        self.create_subscription(Scene, '/scene', self.on_scene, 2)
        self.create_subscription(TrafficLight, '/traffic_light', self.on_light, 5)
        self.create_subscription(Empty, '/crosswalk/reset', self.on_reset, 5)
        self.create_subscription(Odometry, '/odom', self.on_wheel_odom, 10)
        self.loc = Localization(self, self.on_pose)
        self.reseed_anchor = None
        self.create_timer(0.1, self.watchdog)
        ActionServer(self, CrossStreet, '/cross_street', self.execute,
                     goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=group)
        self.get_logger().info(f'ready, mode: {self.mode}')

    # ---------------------------------------------------------------- inputs
    def on_scene(self, msg):
        self.scene, self.scene_t = msg, stamp_to_sec(msg.header.stamp)

    def on_light(self, msg):
        self.light, self.light_t = LIGHT_NAMES[msg.state], stamp_to_sec(msg.header.stamp)
        self.light_age = (msg.age_min, msg.age_max) if msg.age_min >= 0 else None

    def on_reset(self, _):
        """The simulator moves the robot and publishes a new world->odom after about 0.3 s."""
        self.reseed_anchor = self.loc.anchor_count
        with self.lock:
            if self.state != IDLE:
                self.finish(False, 'simulation reset')
        self.stop()

    def on_wheel_odom(self, msg):
        """After a reset the EKF restarts from the wheel pose that world->odom is anchored to."""
        if self.reseed_anchor is None or self.loc.anchor_count <= self.reseed_anchor:
            return
        self.reseed_anchor = None
        out = PoseWithCovarianceStamped()
        out.header.stamp, out.header.frame_id = msg.header.stamp, 'odom'
        out.pose.pose = msg.pose.pose
        for i in range(6):
            out.pose.covariance[7 * i] = 1e-4
        self.set_pose.publish(out)

    def watchdog(self):
        if self.state != IDLE and time.monotonic() - self.last_pose_wall > 0.5:
            self.stop()

    # ------------------------------------------------------------------ action
    def on_goal(self, goal):
        ok = self.state == IDLE and goal.target.y > street.ROAD_HALF + 0.5
        return GoalResponse.ACCEPT if ok else GoalResponse.REJECT

    def execute(self, handle):
        with self.lock:
            self.done.clear()
            self.target = (handle.request.target.x, handle.request.target.y)
            self.stats = {'t0': self.t, 'enter': None, 'leave': None, 'retreats': 0,
                          'refuge': False, 'success': False, 'message': ''}
            self.wait_point, self.x_lane = None, self.lane_x
            self.state, self.maneuver = APPROACH, ''
        timeout = handle.request.timeout
        feedback = CrossStreet.Feedback()
        while not self.done.wait(0.2):
            if handle.is_cancel_requested and abs(self.pose[1]) > street.ROAD_HALF + 0.3:
                with self.lock:          # no abort on the road: leave it first
                    self.finish(False, 'cancelled')
            elif timeout > 0 and self.t - self.stats['t0'] > timeout and self.state in (APPROACH, WAIT):
                with self.lock:
                    self.finish(False, 'time limit')
            feedback.state = f'{self.state} {self.maneuver}'.strip()
            feedback.light = self.light
            if self.pose:
                feedback.distance_to_target = math.dist(self.pose[:2], self.target)
            handle.publish_feedback(feedback)
        s, result = self.stats, CrossStreet.Result()
        result.success, result.message = s['success'], s['message']
        result.retreats, result.used_refuge = s['retreats'], s['refuge']
        if s['enter'] is not None:
            result.wait_time = float(s['enter'] - s['t0'])
            if s['leave'] is not None:
                result.crossing_time = float(s['leave'] - s['enter'])
        if handle.is_cancel_requested:
            handle.canceled()
        elif s['success']:
            handle.succeed()
        else:
            handle.abort()
        return result

    def finish(self, success, message):
        self.stats.update(success=success, message=message)
        self.state, self.maneuver = IDLE, ''
        self.stop()
        self.done.set()

    # -------------------------------------------------------------- control
    def stop(self):
        self.send(0.0, 0.0)

    def send(self, v, w):
        self.v_cmd = v
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(max(-1.8, min(1.8, w)))
        self.cmd.publish(msg)

    def on_pose(self, t, pose, v, _w):
        self.last_pose_wall = time.monotonic()
        self.t, self.pose, self.v = t, pose, v
        with self.lock:
            if self.state == IDLE:
                return
            peds = self.predicted_pedestrians()
            {APPROACH: self.approach, WAIT: self.wait, CROSS: self.cross,
             DEPART: self.depart}[self.state](peds)
        self.status.publish(String(data=f'{self.state}|{self.maneuver}|{self.light}|'
                                        f'{self.v:.2f}|{self.x_lane:.2f}|{self.stats["retreats"]}'))

    def predicted_pedestrians(self):
        """Pedestrians (N, 4) moved forward to the current time."""
        if self.scene is None:
            return np.zeros((0, 4))
        dt = min(0.5, max(0.0, self.t - self.scene_t) + 0.05)
        return np.array([(p.x + p.vx * dt, p.y + p.vy * dt, p.vx, p.vy)
                         for p in self.scene.pedestrians if p.hits >= 2]).reshape(-1, 4)

    def threats(self):
        if self.mode == 'naive' or self.scene is None:
            return []
        delay = max(0.0, self.t - self.scene_t) + 0.08
        x, y, _ = self.pose
        return (policy.car_threats(self.scene.cars, x, y, delay, self.p)
                + policy.cars_start_threats(self.age_now(), self.p))

    def age_now(self):
        if self.light_age is None:
            return None
        dt = self.t - self.light_t
        return self.light_age[0] + dt, self.light_age[1] + dt

    def visible(self):
        return (99.0, 99.0) if self.mode == 'naive' else tuple(self.scene.visible_range)

    def approach(self, peds):
        """Drive to the waiting spot behind the pedestrians."""
        if self.try_enter(peds):
            return
        x, y, yaw = self.pose
        self.wait_point = avoid.wait_spot(self.pose, peds, self.p.queue_x, self.p.queue_y, self.wait_point)
        dist = math.dist(self.wait_point, (x, y))
        if dist < 0.15:
            self.state = WAIT
            self.stop()
            return
        if self.light != 'GREEN' and avoid.someone_passing(self.pose, peds):
            self.stop()                 # there is time until green, people go first
            return
        v, w = 0.0, 0.0
        if not (self.light == 'GREEN' and abs(x) < 1.5):       # green: only straighten up
            v, w = avoid.sidewalk_motion(self.pose, self.wait_point, peds, side=-1)
        if v == 0.0 and (w == 0.0 or self.light == 'GREEN'):
            w = avoid.turn_in_place(self.pose, NORTH, peds)
        self.send(v, w)

    def wait(self, peds):
        """Stand facing the crossing until entering is allowed and safe."""
        if self.try_enter(peds):
            return
        if self.light == 'RED' and math.dist((self.p.queue_x, self.p.queue_y), self.pose[:2]) > 1.0:
            self.state, self.wait_point = APPROACH, None        # do not stand at the curb
        self.send(0.0, avoid.turn_in_place(self.pose, NORTH, peds))

    def try_enter(self, peds):
        x, y, yaw = self.pose
        fresh = (self.scene is not None and self.t - self.scene_t < STALE
                 and self.t - self.light_t < STALE)
        if not fresh or abs(wrap(NORTH - yaw)) > 0.25 or abs(x) > 1.6:
            return False
        if self.mode == 'naive':
            go = self.light == 'GREEN'
        elif self.mode == 'look':
            go = (self.light == 'GREEN' and self.age_now() is not None
                  and self.age_now()[1] < self.p.age_max
                  and policy.reaches_safely(y, self.v, self.p.exit_y, self.threats(), self.p))
        else:
            go = policy.may_enter(y, self.v, self.light, self.age_now(), self.threats(),
                                  self.visible(), self.p)
        if go:
            self.state = CROSS
            self.x_lane = min(1.4, max(-0.4, x))       # start straight ahead, then move smoothly to own path
            self.ped_speed = self.p.v_max
            self.cross(peds)
        return go

    def cross(self, peds):
        """On the road: choose again at every step between going on, the refuge and a retreat."""
        x, y, yaw = self.pose
        threats = self.threats()
        lag = 0.10                                     # pose a moment later, when the drive responds
        y_now = y + self.v * lag
        on_road = y > -street.ROAD_HALF
        if self.mode != 'full':
            kind, goal = policy.GO, self.p.exit_y
        elif not on_road and self.v < 0.8 and not policy.may_enter(
                y, self.v, 'GREEN' if self.light == 'UNKNOWN' else self.light, self.age_now(),
                threats, self.visible(), self.p):
            self.state, self.maneuver = WAIT, ''       # not on the road yet, so keep waiting
            self.stop()
            return
        elif not on_road and self.v < 0.8 and avoid.someone_crossing_path(self.pose, peds):
            self.stop()
            return
        else:
            kind, goal = policy.decide(y_now, self.v, threats, self.visible(), self.p, self.ped_speed)
        self.maneuver = kind

        wanted = self.p.v_max if goal > street.ROAD_HALF else policy.speed_to(y_now, self.p.v_max, goal, self.p)
        urgent = any(th.t_in < 2.5 and abs(y - street.LANE_Y[th.lane]) < self.p.lane_half for th in threats)
        v, lane = avoid.crossing_motion(x, y, self.x_lane, wanted, peds, urgent, self.lane_x)
        if abs(v) > 0.05:
            self.x_lane += max(-0.02, min(0.02, lane - self.x_lane))
        if kind == policy.GO:
            self.ped_speed += 0.2 * (max(0.5, abs(v)) - self.ped_speed)     # slower because of pedestrians

        steer = math.asin(max(-0.35, min(0.35, 1.0 * (x - self.x_lane) / max(0.6, abs(self.v)))))
        yaw_ref = NORTH + (steer if v >= 0 else -steer)
        self.send(v, 3.0 * wrap(yaw_ref - yaw) if abs(v) > 0.05 or abs(yaw - NORTH) > 0.1 else 0.0)

        s = self.stats
        if on_road and s['enter'] is None:
            s['enter'] = self.t
        if abs(y) < 0.3 and abs(self.v) < 0.1:
            s['refuge'] = True
        if kind == policy.BACK and y < self.p.wait_y + 0.1 and abs(self.v) < 0.15:
            s['retreats'] += s['enter'] is not None
            s['enter'] = None
            self.state, self.maneuver, self.wait_point = APPROACH, '', None
            self.stop()
        elif y > street.ROAD_HALF + 0.45:
            s['leave'] = self.t
            self.state, self.maneuver = DEPART, ''

    def depart(self, peds):
        """North sidewalk: drive to the goal between pedestrians."""
        if math.dist(self.pose[:2], self.target) < 0.25:
            self.finish(True, 'goal reached')
            return
        self.send(*avoid.sidewalk_motion(self.pose, self.target, peds, side=1))


def main():
    rclpy.init()
    node = CrossingServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()


if __name__ == '__main__':
    main()
