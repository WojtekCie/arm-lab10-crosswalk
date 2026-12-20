"""Detection and tracking of pedestrians and cars in a point cloud. No ROS here.

Cars: points above the road are split into lanes and grouped in one dimension (along the street);
a Kalman filter with state [position, speed, acceleration] tracks the front bumper.
Pedestrians: DBSCAN in top view, constant-velocity Kalman filter, Hungarian assignment.
"""

import math

import numpy as np
from scipy.optimize import linear_sum_assignment
from sklearn.cluster import DBSCAN

from . import street

MIN_HEIGHT = 0.12            # [m] below this: road surface and lowered curb
CAR_GAP = 2.0                # [m] a larger gap along the lane separates cars
PED_RADIUS = 0.12            # [m] the lidar sees the near side of a person, the center is farther


class CarTrack:
    """Front bumper of a car: Kalman [s, v, a] along the driving direction of its lane."""

    def __init__(self, track_id, lane, front, rear, t):
        self.id, self.lane, self.rear, self.t = track_id, lane, rear, t
        self.x = np.array([front, 11.0, 0.0])
        self.P = np.diag([0.1, 5.0, 3.0]) ** 2
        self.hits, self.last_seen = 1, t

    def predict(self, t):
        dt = t - self.t
        if dt <= 0:
            return
        F = np.array([[1, dt, dt * dt / 2], [0, 1, dt], [0, 0, 1.0]])
        g = np.array([dt ** 3 / 6, dt * dt / 2, dt])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + np.outer(g, g) * 12.0 ** 2     # change of braking: up to about 12 m/s^3
        self.rear += self.x[1] * dt
        self.t = t

    def update(self, front, rear):
        R = 0.12 ** 2
        K = self.P[:, 0] / (self.P[0, 0] + R)
        self.x = self.x + K * (front - self.x[0])
        self.P = self.P - np.outer(K, self.P[0])
        self.x[1] = max(0.0, self.x[1])
        self.x[2] = float(np.clip(self.x[2], -9.0, 4.0))
        self.rear = min(rear, front - 1.0)
        self.hits += 1
        self.last_seen = self.t

    @property
    def speed_std(self):
        return math.sqrt(max(0.0, self.P[1, 1]))


class PedestrianTrack:
    """Constant-velocity Kalman filter, state [x, y, vx, vy]."""

    def __init__(self, track_id, pos, t):
        self.id, self.t = track_id, t
        self.x = np.array([pos[0], pos[1], 0.0, 0.0])
        self.P = np.diag([0.1, 0.1, 1.2, 1.2]) ** 2
        self.hits, self.last_seen = 1, t

    def predict(self, t):
        dt = t - self.t
        if dt <= 0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ G.T * 1.5 ** 2
        self.t = t

    def update(self, pos):
        S = self.P[:2, :2] + np.eye(2) * 0.08 ** 2
        K = self.P[:, :2] @ np.linalg.inv(S)
        self.x = self.x + K @ (np.asarray(pos) - self.x[:2])
        self.P = self.P - K @ self.P[:2]
        self.hits += 1
        self.last_seen = self.t


def lane_clusters(s, gap=CAR_GAP):
    """Groups of points along a lane: list of (front, rear, number of points)."""
    s = np.sort(s)
    groups = np.split(s, np.flatnonzero(np.diff(s) > gap) + 1)
    return [(g[-1], g[0], len(g)) for g in groups if len(g) >= 3]


class SceneTracker:
    def __init__(self):
        self.cars, self.pedestrians = [], []
        self._next_id = 0

    def _new_id(self):
        self._next_id += 1
        return self._next_id

    def update(self, t, points, sensor_xy):
        """points: (N, 3) in the world frame; sensor_xy: lidar position."""
        for track in self.cars + self.pedestrians:
            track.predict(t)
        z = points[:, 2]
        points = points[(z > MIN_HEIGHT) & (z < 2.6) & (np.abs(points[:, 1]) < 7.4)
                        & (np.abs(points[:, 0]) < 40.0)]
        is_car = self._update_cars(t, points)
        self._update_pedestrians(t, points[~is_car], np.asarray(sensor_xy))

    # -------------------------------------------------------------- cars
    def _update_cars(self, t, pts):
        is_car = np.zeros(len(pts), bool)
        for lane in (0, 1):
            y0, d = street.LANE_Y[lane], street.LANE_DIR[lane]
            in_lane = np.abs(pts[:, 1] - y0) < 1.35
            s = d * pts[:, 0]
            tracks = [c for c in self.cars if c.lane == lane]
            # outside the zebra crossing only cars are on the road
            mine = in_lane & (np.abs(s) > street.CROSSWALK_HALF + 0.5)
            # on the crossing: only points inside a car that is already tracked
            for c in tracks:
                if c.hits >= 2:
                    mine |= in_lane & (s > c.rear - 0.5) & (s < c.x[0] + 0.5)
            is_car |= mine | (np.abs(pts[:, 1] - y0) < 1.6) & (np.abs(s) > street.CROSSWALK_HALF + 0.5)
            found = lane_clusters(s[mine])
            if tracks and found:
                cost = np.array([[abs(f[0] - c.x[0]) for f in found] for c in tracks])
                gate = [3.0 if c.hits < 3 else 1.5 for c in tracks]
                for i, j in zip(*linear_sum_assignment(cost)):
                    if cost[i, j] < gate[i]:
                        tracks[i].update(found[j][0], found[j][1])
                        found[j] = None
            for f in found:
                if f is not None and f[1] < 8.0:        # skip a car that has already passed
                    self.cars.append(CarTrack(self._new_id(), lane, f[0], f[1], t))
        self.cars = [c for c in self.cars
                     if t - c.last_seen < (0.45 if c.hits >= 3 else 0.15) and c.rear < 12.0]
        return is_car

    # ----------------------------------------------------------------- pedestrians
    def _update_pedestrians(self, t, pts, sensor):
        keep = (pts[:, 2] < 1.9) & (np.abs(pts[:, 0]) < 14.0)
        for px, py in street.POLES:
            keep &= np.hypot(pts[:, 0] - px, pts[:, 1] - py) > 0.3
        keep &= np.hypot(*(pts[:, :2] - sensor).T) > 0.45       # own body
        found = self._pedestrian_centers(pts[keep][:, :2], sensor)
        tracks = self.pedestrians
        used = set()
        if tracks and len(found):
            cost = np.array([[math.hypot(f[0] - p.x[0], f[1] - p.x[1]) for f in found]
                             for p in tracks])
            for i, j in zip(*linear_sum_assignment(np.minimum(cost, 2.0))):
                if cost[i, j] < 0.6:
                    tracks[i].update(found[j])
                    used.add(j)
        for j, f in enumerate(found):
            if j not in used:
                tracks.append(PedestrianTrack(self._new_id(), f, t))
        self.pedestrians = [p for p in tracks if t - p.last_seen < (0.6 if p.hits >= 3 else 0.15)]

    @staticmethod
    def _pedestrian_centers(xy, sensor):
        if len(xy) < 3:
            return []
        labels = DBSCAN(eps=0.28, min_samples=3).fit_predict(xy)
        centers = []
        for k in range(labels.max() + 1):
            c = xy[labels == k]
            span = c - c.mean(axis=0)
            axis = np.linalg.svd(span, full_matrices=False)[2][0]
            along = span @ axis
            length = along.max() - along.min()
            if length > 3.0:            # a wall or a car, not a person
                continue
            n = max(1, round(length / 0.7))      # several people side by side
            edges = np.linspace(along.min(), along.max() + 1e-6, n + 1)
            for a, b in zip(edges[:-1], edges[1:]):
                part = c[(along >= a) & (along < b)]
                if len(part) >= 3:
                    m = (part.min(axis=0) + part.max(axis=0)) / 2
                    ray = m - sensor
                    centers.append(m + ray / max(np.linalg.norm(ray), 1e-6) * PED_RADIUS)
        return centers


def visible_range(lane, sensor_xy, yaw, ranges, cars, max_range=29.0, step=1.0):
    """How far along the lane (against the traffic) the lidar sees the road.

    ranges: nearest obstacle in 900 directions, from one lidar ring just above the horizon (inf = empty).
    A lane point is hidden when three rays are blocked: the lane center and ±0.8 m.
    A known car ends the check: a hidden car cannot drive through it.
    """
    d, y = street.LANE_DIR[lane], street.LANE_Y[lane]
    s0 = d * sensor_xy[0]
    ahead = [c.x[0] for c in cars if c.lane == lane and c.hits >= 2 and c.x[0] < s0]
    s = s0 - np.arange(2.5, max_range, step)
    if ahead:
        s = s[s > max(ahead)]
    dx = (d * s)[:, None] - sensor_xy[0]
    dy = y + np.array([-0.8, 0.0, 0.8])[None, :] - sensor_xy[1]
    dist = np.hypot(dx, dy)
    azimuth = np.arctan2(dy, np.broadcast_to(dx, dist.shape)) - yaw
    n = len(ranges)
    idx = np.round((azimuth + math.pi) / (2 * math.pi) * n).astype(int) % n
    hidden = np.flatnonzero((ranges[idx] < dist - 0.4).all(axis=1))
    if len(hidden):
        return float(s0 - s[hidden[0]])
    return 99.0 if ahead else max_range
