"""Decisions on the road: go / stop in the refuge between the lanes / retreat. No ROS here.

On the road the robot moves roughly along a straight line (the y axis), so each of the three
options is checked with a short forward simulation: the robot drives to the chosen target with
limited acceleration, while cars occupy their lanes during time intervals computed beforehand.
A target is safe if the robot is never in a lane at the same time as a car.
"""

import math
from dataclasses import dataclass

from . import street


@dataclass
class Params:
    half_length: float = 0.36        # robot with wheels: 0.72 x 0.64 m
    half_width: float = 0.32
    v_max: float = 1.6               # [m/s]
    accel: float = 1.5               # [m/s^2] forward (drive limit)
    decel: float = 3.0               # [m/s^2] braking and accelerating backwards
    latency: float = 0.25            # [s] lidar + computation + drive response
    queue_x: float = 0.0             # waiting spot: behind the pedestrians, the curb stays free
    queue_y: float = -5.0
    wait_y: float = -3.9             # where it retreats to: the lane is clear there
    refuge_y: float = 0.0            # refuge: the middle of the road
    exit_y: float = 4.2              # past the road
    lane_half: float = 1.15 + 0.36 + 0.08   # half a car + half the robot + margin
    margin_front: float = 0.4        # [m] margin in front of a car
    margin_time: float = 0.15        # [s] margin on both sides of the interval
    hidden_speed: float = 14.0       # [m/s] a car that may come out from behind an obstruction
    easy_brake: float = 3.0          # [m/s^2] how hard an attentive driver brakes
    age_min: float = 0.3             # [s] entry: age of green from...
    age_max: float = 10.0            # ...to (steady green lasts 12 s)


@dataclass
class Threat:
    """A car occupies lane `lane` at the robot's position from t_in to t_out [s]."""
    lane: int
    t_in: float
    t_out: float


def car_threats(cars, robot_x, robot_y, delay, p):
    """cars: objects with fields lane, front, rear, speed, speed_std, accel, hits.

    A yielding car is ignored only on a lane the robot is already in. For a lane it has yet to
    enter, the robot must make it even if the driver speeds up again (e.g. they braked for a
    pedestrian and not for the light).
    """
    threats = []
    for c in cars:
        s_robot = street.LANE_DIR[c.lane] * robot_x
        if c.hits < 3:
            fast, slow = (16.0, 6.0) if c.front < -15.0 else (12.0, 3.0)   # speed not known yet
        else:
            fast, slow = c.speed + min(1.5, c.speed_std), max(0.5, c.speed - min(1.5, c.speed_std))
        front = c.front + c.speed * delay
        standing = c.hits >= 3 and c.speed < 0.5 and c.front < s_robot - p.half_width - 0.3
        yielding = standing or (c.hits >= 5 and is_yielding(c, p))
        if yielding:
            entered = robot_y > street.LANE_Y[c.lane] - p.lane_half
            if entered or (c.speed < 1.5 and c.front < -4.0):       # -5 is the stop line
                continue
        rear = min(c.rear, c.front - 4.6) + c.speed * delay
        room = s_robot - p.half_width - p.margin_front - front
        t_in = room / max(fast, 0.5)
        if yielding and room > 0:                           # about to speed up again, 2 m/s^2
            t_in = (math.sqrt(c.speed ** 2 + 4.0 * room) - c.speed) / 2.0
        t_out = (s_robot + p.half_width + 0.3 - rear) / slow
        if t_out > 0:
            threats.append(Threat(c.lane, max(0.0, t_in - p.margin_time), t_out + p.margin_time))
    return threats


def is_yielding(car, p):
    """The car is braking so that it will stop before the line without braking hard."""
    room = street.STOP_LINE + 0.3 - car.front
    if room <= 0.0:
        return False
    need = car.speed ** 2 / (2 * room)
    return need < p.easy_brake and -car.accel > 0.5 * need


# ------------------------------------------------------------------ robot motion
def _step(y, v, v_target, dt, p):
    v += max(-p.decel * dt, min(p.accel * dt, v_target - v))
    return y + v * dt, v


def speed_to(y, v_max, goal, p):
    """Speed from which the robot can still stop at goal."""
    d = goal - y
    if abs(d) < 0.02:
        return 0.0
    brake = p.decel if d > 0 else p.accel       # braking while reversing is accelerating forward
    return math.copysign(min(v_max, math.sqrt(2 * 0.7 * brake * abs(d))), d)


def reaches_safely(y, v, goal, threats, p, v_max=None, dt=0.05, horizon=9.0):
    """Whether driving to goal (and standing there) avoids every car."""
    v_max = p.v_max if v_max is None else max(0.4, v_max)
    t = 0.0
    while t < horizon:
        for th in threats:
            if th.t_in <= t <= th.t_out and abs(y - street.LANE_Y[th.lane]) < p.lane_half:
                return False
        if goal > street.ROAD_HALF:
            if y > street.LANE_Y[1] + p.lane_half:
                return True
            y, v = _step(y, v, v_max, dt, p)
        else:
            if abs(y - goal) < 0.05 and abs(v) < 0.1:
                return True
            y, v = _step(y, v, speed_to(y, p.v_max, goal, p), dt, p)
        t += dt
    return True


def escape(y, v, lane, p, dt=0.05):
    """Fastest way out of a lane: (time, direction +1 forward / -1 back)."""
    lo, hi = street.LANE_Y[lane] - p.lane_half, street.LANE_Y[lane] + p.lane_half
    if y <= lo or y >= hi:
        return 0.0, 1
    times = {}
    for sign in (1, -1):
        a, b, t = y, v, 0.0
        while lo < a < hi and t < 5.0:
            a, b = _step(a, b, sign * p.v_max, dt, p)
            t += dt
        times[sign] = t if (a >= hi if sign > 0 else a <= lo) else 9.0
    return (times[1], 1) if times[1] <= times[-1] else (times[-1], -1)


def escape_exists(y, v, visible, p):
    """Whether the robot can leave the lane if a fast car appears from beyond the visible range."""
    a, b, t = y, v, 0.0
    while t < p.latency + 0.1:
        a, b = _step(a, b, p.v_max, 0.05, p)
        t += 0.05
    for lane in (0, 1):
        need, _ = escape(a, b, lane, p)
        if need > 0.0 and need + p.latency > visible[lane] / p.hidden_speed:
            return False
    return True


# ------------------------------------------------------------------- decisions
GO, REFUGE, BACK = 'GO', 'REFUGE', 'RETREAT'


def may_enter(y, v, light, age, threats, visible, p):
    """Entering the road: certain steady green, enough time, and a safe way across or to the refuge."""
    if light != 'GREEN' or age is None:
        return False
    if age[0] < p.age_min or age[1] > p.age_max:
        return False
    if not escape_exists(p.wait_y + 0.4, 0.8, visible, p):
        return False
    return (reaches_safely(y, v, p.exit_y, threats, p)
            or reaches_safely(y, v, p.refuge_y, threats, p))


def decide(y, v, threats, visible, p, v_max=None):
    """Target on the road: (maneuver, target y). Order of checks = order of preference."""
    seen = escape_exists(y, v, visible, p)
    if seen and reaches_safely(y, v, p.exit_y, threats, p, v_max):
        return GO, p.exit_y
    if y < p.refuge_y + 0.3 and (seen or y > -0.9) and reaches_safely(y, v, p.refuge_y, threats, p):
        return REFUGE, p.refuge_y
    if y < p.refuge_y - 0.15 and reaches_safely(y, v, p.wait_y, threats, p):
        return BACK, p.wait_y
    if y >= p.refuge_y - 0.15 and reaches_safely(y, v, p.refuge_y, threats, p):
        return REFUGE, p.refuge_y
    # nothing is fully safe: take the shortest way out of the lane
    if abs(y - p.refuge_y) <= 0.2:
        return REFUGE, p.refuge_y
    lane = 0 if y < 0 else 1
    if escape(y, v, lane, p)[1] > 0:
        return (REFUGE, p.refuge_y) if lane == 0 else (GO, p.exit_y)
    return (BACK, p.wait_y) if lane == 0 else (REFUGE, p.refuge_y)


def cars_start_threats(age, p):
    """Expected green for cars: both lanes count as occupied during that time."""
    if age is None:
        return []
    start = street.CARS_START + 1.0 - age[1]    # 1 s: from the stop line to the crossing
    end = street.CARS_STOP - age[0]
    return [Threat(lane, max(0.0, start), end) for lane in (0, 1)] if end > 0 else []
