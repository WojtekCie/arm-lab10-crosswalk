import math

import numpy as np

from crosswalk_solution.tracking import SceneTracker, visible_range

rng = np.random.default_rng(1)
SENSOR = np.array([1.0, -3.85])


def person(x, y):
    a = rng.uniform(0, 2 * math.pi, 25)
    return np.stack([x + 0.15 * np.cos(a), y + 0.15 * np.sin(a), rng.uniform(0.3, 1.6, 25)], axis=1)


def car_front(lane, front):
    """Front of a car driving in the given lane: a few points on the bumper."""
    d, y = (1, -1.75) if lane == 0 else (-1, 1.75)
    ys = y + np.linspace(-0.9, 0.9, 9)
    return np.stack([np.full(9, d * front) + rng.normal(0, 0.01, 9), ys, np.full(9, 0.6)], axis=1)


def run(make, n=15, dt=0.1):
    tr = SceneTracker()
    for k in range(n):
        tr.update(k * dt, make(k * dt), SENSOR)
    return tr


def test_car_speed_and_position():
    tr = run(lambda t: np.vstack([car_front(0, -28 + 13 * t), car_front(1, -20 + 8 * t)]))
    cars = {c.lane: c for c in tr.cars}
    assert len(tr.cars) == 2
    assert abs(cars[0].x[1] - 13) < 0.5 and abs(cars[1].x[1] - 8) < 0.5
    assert abs(cars[0].x[0] - (-28 + 13 * 1.4)) < 0.2


def test_braking_car():
    tr = run(lambda t: car_front(0, -28 + 12 * t - 1.5 * t * t), n=25)
    assert tr.cars[0].x[2] < -2.0


def test_pedestrians_do_not_become_cars():
    tr = run(lambda t: np.vstack([person(0.4, -3 + 1.2 * t), person(-1.0, 3 - 1.2 * t)]))
    assert not tr.cars and len(tr.pedestrians) == 2
    vy = sorted(p.x[3] for p in tr.pedestrians)
    assert abs(vy[0] + 1.2) < 0.25 and abs(vy[1] - 1.2) < 0.25


def test_two_people_side_by_side_are_split():
    tr = run(lambda t: np.vstack([person(0.0, 0.0), person(0.65, 0.0)]))
    assert len(tr.pedestrians) == 2


def ranges_with_wall(center_deg, width_deg, dist):
    r = np.full(900, np.inf)
    az = np.degrees(np.arange(900) / 900 * 2 * math.pi - math.pi)
    r[np.abs(az - center_deg) < width_deg] = dist
    return r


def test_visible_range():
    free = np.full(900, np.inf)
    assert visible_range(0, SENSOR, math.pi / 2, free, []) > 28
    # a person 2 m from the robot, exactly towards the oncoming cars (west = +90 deg from the heading)
    blocked = ranges_with_wall(80, 8, 2.0)
    assert visible_range(0, SENSOR, math.pi / 2, blocked, []) < 26
