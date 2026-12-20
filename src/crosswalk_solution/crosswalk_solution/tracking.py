"""Wykrywanie i śledzenie pieszych oraz samochodów w chmurze punktów. Bez ROS-a.

Samochody: punkty nad jezdnią dzielę na pasy i grupuję w jednym wymiarze (wzdłuż ulicy),
śledzę przedni zderzak filtrem Kalmana o stanie [położenie, prędkość, przyspieszenie].
Piesi: DBSCAN w rzucie z góry, filtr Kalmana o stałej prędkości, przypisanie węgierskie.
"""

import math

import numpy as np
from scipy.optimize import linear_sum_assignment
from sklearn.cluster import DBSCAN

from . import street

MIN_HEIGHT = 0.12            # [m] niżej jest jezdnia i obniżony krawężnik
CAR_GAP = 2.0                # [m] większa przerwa wzdłuż pasa rozdziela samochody
NEW_CAR_SPEED = 16.0         # [m/s] zakładana prędkość auta widzianego pierwszy raz
PED_RADIUS = 0.12            # [m] lidar widzi bliższą stronę człowieka, środek jest dalej


class CarTrack:
    """Przedni zderzak auta: Kalman [s, v, a] w kierunku jazdy pasa."""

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
        self.P = F @ self.P @ F.T + np.outer(g, g) * 12.0 ** 2     # zmiana hamowania: do ok. 12 m/s^3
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
    """Kalman o stałej prędkości, stan [x, y, vx, vy]."""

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
    """Grupy punktów wzdłuż pasa: lista (przód, tył, liczba punktów)."""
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
        """points: (N, 3) w ramce world; sensor_xy: położenie lidaru."""
        for track in self.cars + self.pedestrians:
            track.predict(t)
        z = points[:, 2]
        points = points[(z > MIN_HEIGHT) & (z < 2.6) & (np.abs(points[:, 1]) < 7.4)
                        & (np.abs(points[:, 0]) < 40.0)]
        is_car = self._update_cars(t, points)
        self._update_pedestrians(t, points[~is_car], np.asarray(sensor_xy))

    # -------------------------------------------------------------- samochody
    def _update_cars(self, t, pts):
        is_car = np.zeros(len(pts), bool)
        for lane in (0, 1):
            y0, d = street.LANE_Y[lane], street.LANE_DIR[lane]
            in_lane = np.abs(pts[:, 1] - y0) < 1.35
            s = d * pts[:, 0]
            tracks = [c for c in self.cars if c.lane == lane]
            # poza pasami dla pieszych po jezdni jeżdżą tylko auta
            mine = in_lane & (np.abs(s) > street.CROSSWALK_HALF + 0.5)
            # na przejściu: tylko punkty wewnątrz auta, które już śledzę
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
                if f is not None and f[1] < 8.0:        # auto, które już przejechało, pomijam
                    self.cars.append(CarTrack(self._new_id(), lane, f[0], f[1], t))
        self.cars = [c for c in self.cars
                     if t - c.last_seen < (0.45 if c.hits >= 3 else 0.15) and c.rear < 12.0]
        return is_car

    # ----------------------------------------------------------------- piesi
    def _update_pedestrians(self, t, pts, sensor):
        keep = (pts[:, 2] < 1.9) & (np.abs(pts[:, 0]) < 14.0)
        for px, py in street.POLES:
            keep &= np.hypot(pts[:, 0] - px, pts[:, 1] - py) > 0.3
        keep &= np.hypot(*(pts[:, :2] - sensor).T) > 0.45       # własna obudowa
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
            if length > 3.0:            # ściana albo auto, nie człowiek
                continue
            n = max(1, round(length / 0.7))      # kilka osób obok siebie
            edges = np.linspace(along.min(), along.max() + 1e-6, n + 1)
            for a, b in zip(edges[:-1], edges[1:]):
                part = c[(along >= a) & (along < b)]
                if len(part) >= 3:
                    m = (part.min(axis=0) + part.max(axis=0)) / 2
                    ray = m - sensor
                    centers.append(m + ray / max(np.linalg.norm(ray), 1e-6) * PED_RADIUS)
        return centers


def visible_range(lane, sensor_xy, yaw, ranges, cars, max_range=29.0, step=1.0):
    """Do jakiej odległości wzdłuż pasa (pod prąd) lidar widzi jezdnię.

    ranges: najbliższa przeszkoda w 900 kierunkach z dwóch środkowych warstw lidaru (inf = pusto).
    Punkt pasa jest zasłonięty, gdy zasłonięte są trzy promienie: środek pasa i ±0.8 m.
    Znane auto kończy sprawdzanie: ukryty samochód nie może przez nie przejechać.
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
